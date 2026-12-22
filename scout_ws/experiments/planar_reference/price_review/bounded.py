"""Apply exact dominance to the two isolated profiles, without patching any other class or module."""
from types import FunctionType
from ..four77_adapter import adapter
from .ranked import fixed_dp


def isolated(fn, **dependencies):
    environment = dict(fn.__globals__)
    assert dependencies.keys() <= environment.keys()
    environment.update(dependencies)
    code = FunctionType(fn.__code__,environment,fn.__name__,fn.__defaults__,fn.__closure__)
    code.__kwdefaults__ = fn.__kwdefaults__
    return code


class RankedSearch(adapter.PlanarSearch):
    plan = isolated(adapter.PlanarSearch.plan,fixed_dp=fixed_dp)


class Engine(adapter.Engine):
    _ingest = isolated(adapter.Engine._ingest,PlanarSearch=RankedSearch)


create = isolated(adapter.create,Engine=Engine)
assert Engine._ingest.__code__ is adapter.Engine._ingest.__code__
assert RankedSearch.plan.__code__ is adapter.PlanarSearch.plan.__code__
assert adapter.PlanarSearch.plan.__globals__['fixed_dp'] is not fixed_dp
