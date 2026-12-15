"""hardwared's cpu_freq_state diagnostics: read from sysfs (faked here), logged at each power-save change and once a
minute onroad, never a write and never an exception into hardwared's loop."""
import ast
import inspect
import os
import textwrap
import unittest
from unittest.mock import patch

from openpilot.system.hardware import hardwared


def write(path, text):
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, 'w') as f:
    f.write(text)


class TestCpuFreqState(unittest.TestCase):
  def setUp(self):
    from tempfile import TemporaryDirectory
    tmp = TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.cpu = os.path.join(tmp.name, 'cpu')
    self.devfreq = os.path.join(tmp.name, 'devfreq')

  def fake_device(self, *, capped=True):
    for policy, cur in ((0, '1689600'), (4, '1689600' if capped else '2803200')):
      write(os.path.join(self.cpu, 'cpufreq', f'policy{policy}', 'scaling_governor'), 'performance\n')
      write(os.path.join(self.cpu, 'cpufreq', f'policy{policy}', 'scaling_max_freq'), ('1689600' if capped else '2803200') + '\n')
      write(os.path.join(self.cpu, 'cpufreq', f'policy{policy}', 'scaling_cur_freq'), cur + '\n')
    for cpu in range(4, 8):
      write(os.path.join(self.cpu, f'cpu{cpu}', 'online'), '1\n')
    write(os.path.join(self.devfreq, 'soc:qcom,cpu-llcc-ddr-bw', 'governor'), 'bw_hwmon\n')
    write(os.path.join(self.devfreq, 'soc:qcom,cpu-llcc-ddr-bw', 'cur_freq'), '7980\n')
    write(os.path.join(self.devfreq, 'soc:qcom,cpu-llcc-ddr-bw', 'max_freq'), '7980\n')

  def test_reads_both_policies_the_big_cores_and_devfreq(self):
    self.fake_device()
    state = hardwared.cpu_freq_state(self.cpu, self.devfreq)
    self.assertEqual(state['policy0_governor'], 'performance')
    self.assertEqual(state['policy4_max_freq'], 1689600)
    self.assertEqual(state['policy4_cur_freq'], 1689600)
    self.assertEqual([state[f'cpu{cpu}_online'] for cpu in range(4, 8)], [1, 1, 1, 1])
    self.assertEqual(state['devfreq'], {'soc:qcom,cpu-llcc-ddr-bw': {'governor': 'bw_hwmon', 'cur_freq': 7980, 'max_freq': 7980}})
    self.fake_device(capped=False)
    self.assertEqual(hardwared.cpu_freq_state(self.cpu, self.devfreq)['policy4_max_freq'], 2803200)

  def test_missing_or_garbled_files_read_as_none(self):
    write(os.path.join(self.cpu, 'cpufreq', 'policy4', 'scaling_cur_freq'), 'not a number\n')
    write(os.path.join(self.cpu, 'cpu5', 'online'), '')
    os.makedirs(os.path.join(self.cpu, 'cpu6', 'online'))  # a directory: reading it fails
    state = hardwared.cpu_freq_state(self.cpu, self.devfreq)
    self.assertTrue(all(value is None for key, value in state.items() if key != 'devfreq'), state)
    self.assertEqual(state['devfreq'], {})

  def test_the_event_is_logged_and_nothing_is_written(self):
    self.fake_device()
    real = hardwared.cpu_freq_state
    with patch.object(hardwared, 'cpu_freq_state', side_effect=lambda: real(self.cpu, self.devfreq)), \
         patch.object(hardwared.cloudlog, 'event') as event, patch('builtins.open', wraps=open) as opened:
      hardwared.log_cpu_freq_state('power_save', power_save=False)
    event.assert_called_once()
    name, kwargs = event.call_args.args[0], event.call_args.kwargs
    self.assertEqual(name, 'cpu_freq_state')
    self.assertEqual((kwargs['reason'], kwargs['power_save'], kwargs['policy4_max_freq']), ('power_save', False, 1689600))
    self.assertTrue(all(call.args[1:2] in ((), ('r',)) for call in opened.call_args_list), opened.call_args_list)

  def test_a_failure_never_reaches_the_loop(self):
    with patch.object(hardwared.cloudlog, 'event', side_effect=OSError('log unavailable')):
      hardwared.log_cpu_freq_state('onroad')
    with patch.object(hardwared, 'cpu_freq_state', side_effect=RuntimeError('sysfs')):
      hardwared.log_cpu_freq_state('onroad')


class TestCallSites(unittest.TestCase):
  """In hardware_thread: right after every set_power_save, and in the once-a-minute block only while started."""
  def setUp(self):
    self.tree = ast.parse(textwrap.dedent(inspect.getsource(hardwared.hardware_thread)))

  def calls(self, node, name):
    return [sub for sub in ast.walk(node) if isinstance(sub, ast.Call) and ast.unparse(sub.func) == name]

  def test_logged_after_each_power_save_change(self):
    blocks = [node for node in ast.walk(self.tree) if isinstance(node, ast.If) and self.calls(node, 'HARDWARE.set_power_save')]
    self.assertEqual(len(blocks), 1)
    body = [ast.unparse(statement) for statement in blocks[0].body]
    self.assertEqual(body, ['HARDWARE.set_power_save(should_pwrsave)',
                            "log_cpu_freq_state('power_save', power_save=should_pwrsave)"])

  def test_logged_once_a_minute_while_started(self):
    minute = [node for node in ast.walk(self.tree) if isinstance(node, ast.If) and
              ast.unparse(node.test) == 'count % int(60.0 / DT_HW) == 0']
    self.assertEqual(len(minute), 1)
    started = [node for node in minute[0].body if isinstance(node, ast.If) and ast.unparse(node.test) == 'started_ts is not None']
    self.assertEqual([ast.unparse(statement) for statement in started[0].body], ["log_cpu_freq_state('onroad')"])
    self.assertEqual(len(self.calls(self.tree, 'log_cpu_freq_state')), 2)


if __name__ == '__main__':
  unittest.main()
