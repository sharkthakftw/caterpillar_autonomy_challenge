"""Parameter helper: declare-or-get with dynamic typing.

YAML `1000` (int) vs `1000.0` (float) would otherwise make declare_parameter() throw,
so every parameter is declared with dynamic typing and the caller casts.
"""

from rcl_interfaces.msg import ParameterDescriptor

_DYN = ParameterDescriptor(dynamic_typing=True)


def param(node, name, default):
    if node.has_parameter(name):
        value = node.get_parameter(name).value
    else:
        value = node.declare_parameter(name, default, _DYN).value
    return default if value is None else value


def float_list(value, name):
    try:
        return [float(v) for v in value]
    except (TypeError, ValueError):
        raise ValueError(f"parameter '{name}' must be a list of numbers, got {value!r}")
