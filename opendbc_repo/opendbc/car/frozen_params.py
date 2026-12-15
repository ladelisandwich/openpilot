"""The CarParams a process froze after its last write, so constant facts about it are computed once per drive.

card freezes its CarParams at its first step (every write to it is in Car.__init__) and selfdrived freezes the reader
it loads from Params. For that one object, compared by identity, this module keeps the serialized bytes, which
config_cache and the AOL policy caches use instead of serializing a copy on every call, and memo() caches the results
of pure CarParams predicates. Any other CarParams (one a test builds or mutates, or a copy) takes the original path.

FROZEN_PARAMS_VERIFY=1 re-serializes the frozen object on every cached use and raises if it was written after freeze().
"""
import functools
import os

from capnp.lib.capnp import _DynamicStructBuilder, _DynamicStructReader
from opendbc.car.structs import CarParams

VERIFY = os.environ.get('FROZEN_PARAMS_VERIFY') == '1'

_cp = None  # the frozen object (a strong reference, so its id is never reused while it is registered)
_bytes = None
_generation = 0  # bumped by freeze() and thaw(); memo() drops results that belong to an older generation


def snapshot(cp) -> bytes | None:
  """cp serialized from a copy (to_bytes on a builder changes its write state), or None when cp is not a CarParams."""
  cp_type = type(cp)
  if cp_type is not _DynamicStructBuilder and cp_type is not _DynamicStructReader:
    return None
  try:
    if cp.schema != CarParams.schema:
      return None
    copy = cp.copy() if cp_type is _DynamicStructBuilder else cp.as_builder()
    return copy.to_bytes()
  except Exception:
    return None


def freeze(cp) -> bytes | None:
  """Register cp as this process's CarParams. Call it after the last write; returns its bytes (None: not registered)."""
  global _cp, _bytes, _generation
  key = snapshot(cp)
  _cp, _bytes = (cp, key) if key is not None else (None, None)
  _generation += 1
  return key


def thaw() -> None:
  """Forget the frozen CarParams (tests)."""
  global _cp, _bytes, _generation
  _cp = _bytes = None
  _generation += 1


def frozen(cp) -> bool:
  return cp is _cp and cp is not None


def frozen_bytes(cp) -> bytes | None:
  """The bytes freeze() recorded, only for that exact object."""
  if cp is not _cp or cp is None:
    return None
  if VERIFY:
    _verify(cp)
  return _bytes


def _same_content(a: bytes, b: bytes) -> bool:
  with CarParams.from_bytes(a) as first, CarParams.from_bytes(b) as second:
    return bool(first.to_dict(verbose=True) == second.to_dict(verbose=True))


def unchanged(cp) -> bool:
  """cp is the frozen CarParams and its content is what freeze() recorded. Content, not bytes: reading an unset struct
  field of a builder allocates a default struct in its message, which changes the bytes but not a single value."""
  if cp is not _cp or cp is None:
    return False
  current = snapshot(cp)
  return current == _bytes or (current is not None and _same_content(current, _bytes))


def refresh(cp) -> bool:
  """For the frozen CarParams, once per step (about 1 us): if its content is no longer what freeze() recorded, freeze it
  again, so every memo restarts from the new content. Nothing writes card's CarParams after Car.__init__; this keeps a
  write that does happen (a bug, or a test editing it) from being answered from the cache after the next step. Returns
  whether it changed. Equal content in new bytes (a read allocated a default struct) only replaces the recorded bytes."""
  global _bytes
  if cp is not _cp or cp is None:
    return False
  current = snapshot(cp)
  if current == _bytes:
    return False
  if current is not None and _same_content(current, _bytes):
    _bytes = current
    return False
  freeze(cp)
  return True


def _verify(cp) -> None:
  if not unchanged(cp):
    raise AssertionError('CarParams written after frozen_params.freeze(): cached results would be stale')


def memo(fn):
  """fn(cp, ...) computed once per argument set for the frozen CarParams; for any other cp, fn itself.

  Only for functions whose result depends on nothing but cp and hashable arguments, and is immutable."""
  results = {}
  owner = [None]  # the generation the cached results belong to

  @functools.wraps(fn)
  def wrapper(cp, *args, **kwargs):
    if cp is not _cp or cp is None:
      return fn(cp, *args, **kwargs)
    if VERIFY:
      _verify(cp)
    if owner[0] != _generation:
      results.clear()
      owner[0] = _generation
    key = (args, tuple(kwargs.items())) if kwargs else (args,)  # a call site's keyword order is fixed
    try:
      return results[key]
    except KeyError:
      pass
    except TypeError:  # an unhashable argument
      return fn(cp, *args, **kwargs)
    value = results[key] = fn(cp, *args, **kwargs)
    return value

  wrapper.frozen_memo_of = fn
  return wrapper
