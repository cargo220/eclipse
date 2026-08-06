#!/usr/bin/env python3
"""Generic numeric-field calculations for rosbag2 data.

The module keeps ROS imports lazy so the web server and pure calculation tests
can load without a sourced ROS environment. Bag reads still require ROS2 and
the workspace setup to be sourced by the caller.
"""

from __future__ import annotations

import ast
import base64
import bisect
import io
import math
import operator
import re
import statistics
from pathlib import Path


MAX_SIGNALS = 2
MAX_SEQUENCE_FIELDS = 64
FIELD_TOKEN_RE = re.compile(r"([^\.\[\]]+)|\[(\d+)\]")
VALID_FILTER_OPERATORS = {"gt", "gte", "lt", "lte", "eq", "neq", "abs_gte", "abs_lte"}

# ROS message definitions usually do not carry engineering-unit metadata. Keep
# the registry explicit and require the caller to confirm a source unit.
UNIT_DEFINITIONS = {
    "raw": {"label": "raw / 단위 미지정", "dimension": "raw", "factor": 1.0},
    "1": {"label": "무차원", "dimension": "dimensionless", "factor": 1.0},
    "%": {"label": "%", "dimension": "dimensionless", "factor": 0.01},
    "mm": {"label": "mm", "dimension": "length", "factor": 0.001},
    "cm": {"label": "cm", "dimension": "length", "factor": 0.01},
    "m": {"label": "m", "dimension": "length", "factor": 1.0},
    "km": {"label": "km", "dimension": "length", "factor": 1000.0},
    "ms": {"label": "ms", "dimension": "time", "factor": 0.001},
    "s": {"label": "s", "dimension": "time", "factor": 1.0},
    "min": {"label": "min", "dimension": "time", "factor": 60.0},
    "mm/s": {"label": "mm/s", "dimension": "speed", "factor": 0.001},
    "cm/s": {"label": "cm/s", "dimension": "speed", "factor": 0.01},
    "m/s": {"label": "m/s", "dimension": "speed", "factor": 1.0},
    "km/h": {"label": "km/h", "dimension": "speed", "factor": 1000.0 / 3600.0},
    "deg": {"label": "deg", "dimension": "angle", "factor": math.pi / 180.0},
    "rad": {"label": "rad", "dimension": "angle", "factor": 1.0},
    "rpm": {"label": "rpm", "dimension": "angular_speed", "factor": 2.0 * math.pi / 60.0},
    "rad/s": {"label": "rad/s", "dimension": "angular_speed", "factor": 1.0},
    "g": {"label": "g", "dimension": "mass", "factor": 0.001},
    "kg": {"label": "kg", "dimension": "mass", "factor": 1.0},
    "N": {"label": "N", "dimension": "force", "factor": 1.0},
    "kN": {"label": "kN", "dimension": "force", "factor": 1000.0},
    "N*m": {"label": "N·m", "dimension": "torque", "factor": 1.0},
    "kgf*cm": {"label": "kgf·cm", "dimension": "torque", "factor": 0.0980665},
    "mA": {"label": "mA", "dimension": "current", "factor": 0.001},
    "A": {"label": "A", "dimension": "current", "factor": 1.0},
    "V": {"label": "V", "dimension": "voltage", "factor": 1.0},
    "W": {"label": "W", "dimension": "power", "factor": 1.0},
    "kW": {"label": "kW", "dimension": "power", "factor": 1000.0},
    "J": {"label": "J", "dimension": "energy", "factor": 1.0},
    "Wh": {"label": "Wh", "dimension": "energy", "factor": 3600.0},
    "m/s^2": {"label": "m/s²", "dimension": "acceleration", "factor": 1.0},
    "g0": {"label": "g (중력가속도)", "dimension": "acceleration", "factor": 9.80665},
}

DIMENSION_LABELS = {
    "raw": "단위 미지정",
    "dimensionless": "무차원",
    "length": "길이",
    "time": "시간",
    "speed": "속도",
    "angle": "각도",
    "angular_speed": "각속도",
    "mass": "질량",
    "force": "힘",
    "torque": "토크",
    "current": "전류",
    "voltage": "전압",
    "power": "동력",
    "energy": "에너지",
    "acceleration": "가속도",
}

# Dimension vector order: length, mass, time, current, angle, raw.
DIMENSION_VECTORS = {
    "dimensionless": (0, 0, 0, 0, 0, 0),
    "length": (1, 0, 0, 0, 0, 0),
    "time": (0, 0, 1, 0, 0, 0),
    "speed": (1, 0, -1, 0, 0, 0),
    "angle": (0, 0, 0, 0, 1, 0),
    "angular_speed": (0, 0, -1, 0, 1, 0),
    "mass": (0, 1, 0, 0, 0, 0),
    "force": (1, 1, -2, 0, 0, 0),
    "torque": (2, 1, -2, 0, 0, 0),
    "current": (0, 0, 0, 1, 0, 0),
    "voltage": (2, 1, -3, -1, 0, 0),
    "power": (2, 1, -3, 0, 0, 0),
    "energy": (2, 1, -2, 0, 0, 0),
    "acceleration": (1, 0, -2, 0, 0, 0),
    "raw": (0, 0, 0, 0, 0, 1),
}

FORMULA_PRESETS = {
    "convert": {
        "label": "단위 변환",
        "formula": "A",
        "display_formula": "A → 목표 단위",
        "required_signals": 1,
        "input_dimensions": {},
        "output_dimension": "same_as_a",
        "constants": [],
    },
    "angular_to_linear": {
        "label": "각속도 → 선속도",
        "formula": "A * radius",
        "display_formula": "v = ω × r",
        "required_signals": 1,
        "input_dimensions": {"A": "angular_speed"},
        "output_dimension": "speed",
        "constants": [
            {"name": "radius", "label": "바퀴 반지름", "default": 0.1, "unit": "m", "positive": True}
        ],
    },
    "force_from_torque": {
        "label": "토크 → 접선력",
        "ui_available": False,
        "ui_unavailable_reason": "실측 토크 또는 전류-토크 보정식이 필요합니다.",
        "formula": "A / radius",
        "display_formula": "F = τ ÷ r",
        "required_signals": 1,
        "input_dimensions": {"A": "torque"},
        "output_dimension": "force",
        "constants": [
            {"name": "radius", "label": "작용 반지름", "default": 0.1, "unit": "m", "positive": True}
        ],
    },
    "torque_from_force": {
        "label": "힘 → 토크",
        "ui_available": False,
        "ui_unavailable_reason": "실측 힘 또는 모터 보정식이 필요합니다.",
        "formula": "A * radius",
        "display_formula": "τ = F × r",
        "required_signals": 1,
        "input_dimensions": {"A": "force"},
        "output_dimension": "torque",
        "constants": [
            {"name": "radius", "label": "작용 반지름", "default": 0.1, "unit": "m", "positive": True}
        ],
    },
    "rotational_power": {
        "label": "토크 × 각속도 → 동력",
        "ui_available": False,
        "ui_unavailable_reason": "검증된 토크 입력이 필요합니다.",
        "formula": "A * B",
        "display_formula": "P = τ × ω",
        "required_signals": 2,
        "input_dimensions": {"A": "torque", "B": "angular_speed"},
        "output_dimension": "power",
        "constants": [],
    },
    "slip_ratio": {
        "label": "휠·차체 속도 → 슬립률",
        "formula": "(A - B) / max(abs(A), epsilon)",
        "display_formula": "slip = (v_wheel - v_body) ÷ max(|v_wheel|, ε)",
        "required_signals": 2,
        "input_dimensions": {"A": "speed", "B": "speed"},
        "output_dimension": "dimensionless",
        "constants": [
            {"name": "epsilon", "label": "0 나눗셈 방지값", "default": 0.001, "unit": "m/s", "positive": True}
        ],
    },
    "vector_magnitude": {
        "label": "두 성분 벡터 크기",
        "formula": "sqrt(A ** 2 + B ** 2)",
        "display_formula": "magnitude = √(A² + B²)",
        "required_signals": 2,
        "input_dimensions": {"B": "same_as_a"},
        "output_dimension": "same_as_a",
        "constants": [],
    },
    "linear_calibration": {
        "label": "선형 보정",
        "formula": "scale * A + offset",
        "display_formula": "y = scale × A + offset",
        "required_signals": 1,
        "input_dimensions": {},
        "output_dimension": "same_as_a",
        "constants": [
            {"name": "scale", "label": "배율", "default": 1.0, "unit": "1"},
            {"name": "offset", "label": "오프셋(SI 기준)", "default": 0.0, "unit": "SI"},
        ],
    },
    "integrate_speed": {
        "label": "속도 적분 → 이동거리",
        "formula": "integral(A, t)",
        "display_formula": "distance = ∫ v dt",
        "required_signals": 1,
        "input_dimensions": {"A": "speed"},
        "output_dimension": "length",
        "constants": [],
        "temporal": "integral",
    },
    "differentiate_speed": {
        "label": "속도 미분 → 가속도",
        "formula": "d(A) / dt",
        "display_formula": "acceleration = Δv ÷ Δt",
        "required_signals": 1,
        "input_dimensions": {"A": "speed"},
        "output_dimension": "acceleration",
        "constants": [],
        "temporal": "derivative",
    },
    "custom": {
        "label": "사용자 공식",
        "formula": "",
        "display_formula": "A/B와 C1·C2·C3로 직접 작성",
        "required_signals": 1,
        "max_signals": 2,
        "input_dimensions": {},
        "output_dimension": "user_selected",
        "constants": [
            {"name": "C1", "label": "상수 C1", "default": 0.0, "unit": "SI"},
            {"name": "C2", "label": "상수 C2", "default": 0.0, "unit": "SI"},
            {"name": "C3", "label": "상수 C3", "default": 0.0, "unit": "SI"},
        ],
    },
}

SAFE_BINARY_OPERATORS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.Pow: operator.pow,
}
SAFE_UNARY_OPERATORS = {ast.UAdd: operator.pos, ast.USub: operator.neg}
SAFE_FUNCTIONS = {"abs": abs, "sqrt": math.sqrt, "min": min, "max": max}
SAFE_FUNCTION_ARITIES = {"abs": (1, 1), "sqrt": (1, 1), "min": (2, 4), "max": (2, 4)}


def finite_float(value):
    if isinstance(value, bool):
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def unit_catalog():
    return [
        {
            "symbol": symbol,
            "label": definition["label"],
            "dimension": definition["dimension"],
            "dimension_label": DIMENSION_LABELS[definition["dimension"]],
        }
        for symbol, definition in UNIT_DEFINITIONS.items()
    ]


def formula_catalog():
    return [
        {"id": preset_id, **definition}
        for preset_id, definition in FORMULA_PRESETS.items()
    ]


def calculator_metadata():
    return {
        "units": unit_catalog(),
        "formulas": formula_catalog(),
        "custom_expression": {
            "variables": ["A", "B", "C1", "C2", "C3"],
            "functions": sorted(SAFE_FUNCTIONS),
            "operators": ["+", "-", "*", "/", "**"],
            "max_length": 200,
            "max_nodes": 64,
        },
    }


def get_unit(unit_symbol):
    symbol = str(unit_symbol or "raw").strip() or "raw"
    definition = UNIT_DEFINITIONS.get(symbol)
    if definition is None:
        raise ValueError(f"Unsupported unit: {symbol}")
    return symbol, definition


def convert_unit_value(value, source_unit, target_unit):
    parsed = finite_float(value)
    if parsed is None:
        return None
    source_symbol, source = get_unit(source_unit)
    target_symbol, target = get_unit(target_unit)
    if source["dimension"] != target["dimension"]:
        raise ValueError(
            f"Incompatible units: {source_symbol} ({DIMENSION_LABELS[source['dimension']]}) "
            f"cannot convert to {target_symbol} ({DIMENSION_LABELS[target['dimension']]})"
        )
    converted = parsed * source["factor"] / target["factor"]
    return converted if math.isfinite(converted) else None


def convert_series_to_si(points, source_unit):
    _symbol, definition = get_unit(source_unit)
    converted = []
    for point in normalize_series(points):
        value = point["value"] * definition["factor"]
        if math.isfinite(value):
            converted.append({**point, "value": value})
    return converted


def _expression_node_count(node):
    return sum(1 for _item in ast.walk(node))


def compile_safe_expression(expression, allowed_names):
    source = str(expression or "").strip()
    if not source:
        raise ValueError("Custom expression is required")
    if len(source) > 200:
        raise ValueError("Custom expression must be 200 characters or fewer")
    try:
        tree = ast.parse(source, mode="eval")
    except SyntaxError as exc:
        raise ValueError(f"Invalid custom expression syntax: {exc.msg}") from exc
    if _expression_node_count(tree) > 64:
        raise ValueError("Custom expression is too complex")

    allowed = set(allowed_names)
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            if node.id not in allowed and node.id not in SAFE_FUNCTIONS:
                raise ValueError(f"Unknown name in custom expression: {node.id}")
        elif isinstance(node, ast.Call):
            function_name = node.func.id if isinstance(node.func, ast.Name) else None
            minimum, maximum = SAFE_FUNCTION_ARITIES.get(function_name, (0, 0))
            if (
                not isinstance(node.func, ast.Name)
                or node.func.id not in SAFE_FUNCTIONS
                or node.keywords
                or not minimum <= len(node.args) <= maximum
            ):
                raise ValueError(
                    "Allowed functions: abs/sqrt with 1 argument, min/max with 2 to 4 arguments"
                )
        elif isinstance(node, ast.BinOp):
            if type(node.op) not in SAFE_BINARY_OPERATORS:
                raise ValueError("Only +, -, *, /, and ** operators are allowed")
        elif isinstance(node, ast.UnaryOp):
            if type(node.op) not in SAFE_UNARY_OPERATORS:
                raise ValueError("Only unary + and - are allowed")
        elif isinstance(node, ast.Constant):
            if isinstance(node.value, bool) or not isinstance(node.value, (int, float)):
                raise ValueError("Only numeric constants are allowed")
        elif isinstance(
            node,
            (
                ast.Expression,
                ast.Load,
                ast.Add,
                ast.Sub,
                ast.Mult,
                ast.Div,
                ast.Pow,
                ast.UAdd,
                ast.USub,
            ),
        ):
            continue
        elif not isinstance(node, (ast.Name, ast.Call, ast.BinOp, ast.UnaryOp, ast.Constant)):
            raise ValueError(f"Unsupported expression element: {type(node).__name__}")
    return tree.body


def evaluate_expression_node(node, variables, depth=0):
    if depth > 12:
        raise ValueError("Custom expression is nested too deeply")
    if isinstance(node, ast.Constant):
        return float(node.value)
    if isinstance(node, ast.Name):
        if node.id not in variables:
            raise ValueError(f"Missing value for {node.id}")
        return variables[node.id]
    if isinstance(node, ast.UnaryOp):
        return SAFE_UNARY_OPERATORS[type(node.op)](
            evaluate_expression_node(node.operand, variables, depth + 1)
        )
    if isinstance(node, ast.BinOp):
        left = evaluate_expression_node(node.left, variables, depth + 1)
        right = evaluate_expression_node(node.right, variables, depth + 1)
        if isinstance(node.op, ast.Pow) and abs(right) > 10.0:
            raise ValueError("Exponent magnitude must be 10 or less")
        return SAFE_BINARY_OPERATORS[type(node.op)](left, right)
    if isinstance(node, ast.Call):
        values = [evaluate_expression_node(arg, variables, depth + 1) for arg in node.args]
        return SAFE_FUNCTIONS[node.func.id](*values)
    raise ValueError(f"Unsupported expression element: {type(node).__name__}")


def safe_expression_value(compiled_expression, variables):
    try:
        value = evaluate_expression_node(compiled_expression, variables)
    except (ArithmeticError, OverflowError, TypeError, ValueError):
        return None
    return finite_float(value)


def referenced_expression_variables(compiled_expression):
    return {
        node.id
        for node in ast.walk(compiled_expression)
        if isinstance(node, ast.Name) and node.id in {"A", "B"}
    }


def _dimension_add(left, right):
    return tuple(left_value + right_value for left_value, right_value in zip(left, right))


def _dimension_subtract(left, right):
    return tuple(left_value - right_value for left_value, right_value in zip(left, right))


def format_dimension_vector(vector):
    for name, known_vector in DIMENSION_VECTORS.items():
        if vector == known_vector:
            return DIMENSION_LABELS[name]
    bases = ("L", "M", "T", "I", "angle", "raw")
    parts = [
        f"{base}^{exponent}" if exponent != 1 else base
        for base, exponent in zip(bases, vector)
        if exponent
    ]
    return " · ".join(parts) or DIMENSION_LABELS["dimensionless"]


def infer_expression_dimension(node, variable_dimensions):
    dimensionless = DIMENSION_VECTORS["dimensionless"]
    if isinstance(node, ast.Constant):
        return dimensionless
    if isinstance(node, ast.Name):
        return variable_dimensions.get(node.id, dimensionless)
    if isinstance(node, ast.UnaryOp):
        return infer_expression_dimension(node.operand, variable_dimensions)
    if isinstance(node, ast.BinOp):
        left = infer_expression_dimension(node.left, variable_dimensions)
        right = infer_expression_dimension(node.right, variable_dimensions)
        if isinstance(node.op, (ast.Add, ast.Sub)):
            if left != right:
                raise ValueError(
                    "Addition and subtraction require matching dimensions: "
                    f"{format_dimension_vector(left)} vs {format_dimension_vector(right)}"
                )
            return left
        if isinstance(node.op, ast.Mult):
            return _dimension_add(left, right)
        if isinstance(node.op, ast.Div):
            return _dimension_subtract(left, right)
        if isinstance(node.op, ast.Pow):
            if not isinstance(node.right, ast.Constant) or isinstance(node.right.value, bool):
                raise ValueError("A dimensional exponent must be an integer literal")
            exponent = finite_float(node.right.value)
            if exponent is None or not exponent.is_integer() or not -4 <= exponent <= 4:
                raise ValueError("A dimensional exponent must be an integer from -4 to 4")
            return tuple(int(exponent) * value for value in left)
    if isinstance(node, ast.Call):
        dimensions = [infer_expression_dimension(arg, variable_dimensions) for arg in node.args]
        if node.func.id == "abs":
            return dimensions[0]
        if node.func.id == "sqrt":
            if any(value % 2 for value in dimensions[0]):
                raise ValueError(
                    f"sqrt requires even dimension exponents, not {format_dimension_vector(dimensions[0])}"
                )
            return tuple(value // 2 for value in dimensions[0])
        if any(dimension != dimensions[0] for dimension in dimensions[1:]):
            raise ValueError(f"{node.func.id} arguments must use matching dimensions")
        return dimensions[0]
    raise ValueError(f"Cannot infer dimension for {type(node).__name__}")


def derivation_constants(definition, requested):
    raw_constants = requested.get("constants") or {}
    if not isinstance(raw_constants, dict):
        raise ValueError("Derivation constants must be an object")
    constants = {}
    for constant in definition.get("constants", []):
        name = constant["name"]
        value = raw_constants.get(name, constant.get("default"))
        parsed = finite_float(value)
        if parsed is None:
            raise ValueError(f"Derivation constant {name} must be a finite number")
        if constant.get("positive") and parsed <= 0.0:
            raise ValueError(f"Derivation constant {name} must be greater than 0")
        constants[name] = parsed
    return constants


def _validate_derivation_dimensions(definition, input_units, output_unit):
    dimensions = []
    for unit in input_units:
        _symbol, unit_definition = get_unit(unit)
        dimensions.append(unit_definition["dimension"])

    for variable, expected in definition.get("input_dimensions", {}).items():
        index = 0 if variable == "A" else 1
        if index >= len(dimensions):
            raise ValueError(f"Formula requires signal {variable}")
        actual = dimensions[index]
        required = dimensions[0] if expected == "same_as_a" else expected
        if actual != required:
            raise ValueError(
                f"Signal {variable} must use a {DIMENSION_LABELS[required]} unit, "
                f"not {DIMENSION_LABELS[actual]}"
            )

    output_dimension = definition.get("output_dimension")
    if output_dimension == "same_as_a":
        output_dimension = dimensions[0]
    _output_symbol, output_definition = get_unit(output_unit)
    dimension_verified = output_dimension != "user_selected"
    if dimension_verified and output_definition["dimension"] != output_dimension:
        raise ValueError(
            f"Formula output requires a {DIMENSION_LABELS[output_dimension]} unit, "
            f"not {DIMENSION_LABELS[output_definition['dimension']]}"
        )
    return output_definition["dimension"], dimension_verified


def _temporal_derivation(points, temporal_mode):
    source = normalize_series(points)
    output = []
    segments = {}
    for point in source:
        segments.setdefault(point.get("segment", 0), []).append(point)
    cumulative = 0.0
    for segment, segment_points in segments.items():
        if temporal_mode == "integral":
            output.append(
                {"t": segment_points[0]["t"], "value": cumulative, "segment": segment}
            )
            for left, right in zip(segment_points, segment_points[1:]):
                delta_t = right["t"] - left["t"]
                if delta_t <= 0.0:
                    continue
                cumulative += delta_t * (left["value"] + right["value"]) * 0.5
                output.append({"t": right["t"], "value": cumulative, "segment": segment})
        elif temporal_mode == "derivative":
            for left, right in zip(segment_points, segment_points[1:]):
                delta_t = right["t"] - left["t"]
                if delta_t <= 0.0:
                    continue
                output.append(
                    {
                        "t": right["t"],
                        "value": (right["value"] - left["value"]) / delta_t,
                        "segment": segment,
                    }
                )
    return output


def calculate_derived_signal(signal_points, signal_definitions, derivation):
    if not derivation:
        return None
    if not isinstance(derivation, dict):
        raise ValueError("Derivation must be an object")
    preset_id = str(derivation.get("preset", "none")).strip() or "none"
    if preset_id == "none":
        return None
    definition = FORMULA_PRESETS.get(preset_id)
    if definition is None:
        raise ValueError(f"Unsupported formula preset: {preset_id}")
    required_signals = definition["required_signals"]
    if len(signal_points) < required_signals:
        raise ValueError(f"Formula {preset_id} requires {required_signals} signals")

    input_units = [signal.get("unit", "raw") for signal in signal_definitions]
    output_unit = str(derivation.get("output_unit", "")).strip()
    if not output_unit:
        raise ValueError("Derivation output_unit is required")
    constants = derivation_constants(definition, derivation)
    expression = (
        str(derivation.get("expression", "")).strip()
        if preset_id == "custom"
        else definition["formula"]
    )
    compiled = None
    referenced_variables = set()
    input_indexes = list(range(required_signals))
    if preset_id == "custom":
        compiled = compile_safe_expression(
            expression,
            {"A", "B", "C1", "C2", "C3", *constants},
        )
        referenced_variables = referenced_expression_variables(compiled)
        if "B" in referenced_variables and len(signal_points) < 2:
            raise ValueError("Custom expression references B, but signal B is not selected")
        input_indexes = sorted(
            {0 if variable == "A" else 1 for variable in referenced_variables}
        ) or [0]

        variable_dimensions = {
            "C1": DIMENSION_VECTORS["dimensionless"],
            "C2": DIMENSION_VECTORS["dimensionless"],
            "C3": DIMENSION_VECTORS["dimensionless"],
            **{
                name: DIMENSION_VECTORS[get_unit(input_units[index])[1]["dimension"]]
                for name, index in (("A", 0), ("B", 1))
                if index < len(input_units)
            },
        }
        inferred_dimension = infer_expression_dimension(compiled, variable_dimensions)
        _output_symbol, output_definition = get_unit(output_unit)
        expected_dimension = DIMENSION_VECTORS[output_definition["dimension"]]
        if inferred_dimension != expected_dimension:
            raise ValueError(
                "Custom expression result dimension is "
                f"{format_dimension_vector(inferred_dimension)}, but {output_unit} is "
                f"{format_dimension_vector(expected_dimension)}"
            )
        output_dimension = output_definition["dimension"]
        dimension_verified = True
    else:
        output_dimension, dimension_verified = _validate_derivation_dimensions(
            definition,
            input_units[:required_signals],
            output_unit,
        )

    converted_inputs = {
        index: convert_series_to_si(signal_points[index], input_units[index])
        for index in input_indexes
    }

    temporal_mode = definition.get("temporal")
    skipped_samples = 0
    if temporal_mode:
        derived_si = _temporal_derivation(converted_inputs[0], temporal_mode)
        skipped_samples = max(0, len(converted_inputs[0]) - len(derived_si))
    else:
        if compiled is None:
            allowed_names = {"A", "C1", "C2", "C3", *constants}
            if required_signals == 2:
                allowed_names.add("B")
            compiled = compile_safe_expression(expression, allowed_names)
            referenced_variables = {"A", "B"} if required_signals == 2 else {"A"}

        anchor_index = 1 if referenced_variables == {"B"} else 0
        primary = converted_inputs[anchor_index]
        secondary_values = None
        if {"A", "B"}.issubset(referenced_variables):
            primary, secondary_values = interpolate_matching_segments(
                converted_inputs[1],
                converted_inputs[0],
            )
            anchor_index = 0
        derived_si = []
        for index, point in enumerate(primary):
            variables = {**constants}
            variables["B" if anchor_index == 1 else "A"] = point["value"]
            if secondary_values is not None:
                secondary_value = finite_float(secondary_values[index])
                if secondary_value is None:
                    skipped_samples += 1
                    continue
                variables["B"] = secondary_value
            value = safe_expression_value(compiled, variables)
            if value is None:
                skipped_samples += 1
                continue
            derived_si.append({**point, "value": value})

    _output_symbol, output_definition = get_unit(output_unit)
    derived_points = [
        {**point, "value": point["value"] / output_definition["factor"]}
        for point in derived_si
        if math.isfinite(point["value"] / output_definition["factor"])
    ]
    if not derived_points:
        raise ValueError("The derivation produced no finite samples")

    alias = str(derivation.get("alias", "")).strip() or definition["label"]
    recipe_input_units = {
        chr(ord("A") + index): input_units[index]
        for index in input_indexes
    }
    return {
        "key": "derived",
        "kind": "derived",
        "alias": alias,
        "unit": output_unit,
        "dimension": output_dimension,
        "stats": series_stats(derived_points),
        "stat_units": series_stat_units(output_unit),
        "points": downsample(derived_points),
        "raw_sample_count": len(derived_points),
        "evaluated_sample_count": len(derived_points),
        "skipped_sample_count": skipped_samples,
        "recipe": {
            "preset": preset_id,
            "label": definition["label"],
            "expression": expression,
            "display_formula": definition["display_formula"],
            "input_units": recipe_input_units,
            "constants": constants,
            "output_unit": output_unit,
            "dimension_verified": dimension_verified,
        },
        "_full_points": derived_points,
    }


def summary_stats(values):
    clean = [parsed for value in values if (parsed := finite_float(value)) is not None]
    if not clean:
        return {
            "count": 0,
            "mean": None,
            "median": None,
            "std": None,
            "min": None,
            "max": None,
            "range": None,
            "rms": None,
            "sum": None,
        }
    mean_value = statistics.fmean(clean)
    std_value = statistics.stdev(clean) if len(clean) > 1 else 0.0
    min_value = min(clean)
    max_value = max(clean)
    return {
        "count": len(clean),
        "mean": round(mean_value, 9),
        "median": round(statistics.median(clean), 9),
        "std": round(std_value, 9),
        "min": round(min_value, 9),
        "max": round(max_value, 9),
        "range": round(max_value - min_value, 9),
        "rms": round(math.sqrt(statistics.fmean(value * value for value in clean)), 9),
        "sum": round(sum(clean), 9),
    }


def series_stats(points):
    source = normalize_series(points)
    result = summary_stats(point["value"] for point in source)
    if not source:
        return {**result, "duration": None, "delta": None, "integral": None}
    duration = 0.0
    delta = 0.0
    integral = 0.0
    segments = {}
    for point in source:
        segments.setdefault(point.get("segment", 0), []).append(point)
    for segment_points in segments.values():
        duration += segment_points[-1]["t"] - segment_points[0]["t"]
        delta += segment_points[-1]["value"] - segment_points[0]["value"]
        for left, right in zip(segment_points, segment_points[1:]):
            delta_t = right["t"] - left["t"]
            if delta_t > 0.0:
                integral += delta_t * (left["value"] + right["value"]) * 0.5
    return {
        **result,
        "duration": round(duration, 9),
        "delta": round(delta, 9),
        "integral": round(integral, 9),
    }


def series_stat_units(unit):
    value_unit = unit or "raw"
    return {
        "count": "samples",
        "duration": "s",
        "mean": value_unit,
        "median": value_unit,
        "std": value_unit,
        "min": value_unit,
        "max": value_unit,
        "range": value_unit,
        "rms": value_unit,
        "sum": value_unit,
        "delta": value_unit,
        "integral": f"{value_unit}·s",
    }


def flatten_numeric_fields(value, prefix="", max_sequence_fields=MAX_SEQUENCE_FIELDS):
    """Return numeric leaf paths from a ROS message or a plain Python value."""
    result = {}
    if value is None or isinstance(value, (str, bytes, bytearray, bool)):
        return result
    parsed = finite_float(value)
    if parsed is not None:
        if prefix:
            result[prefix] = parsed
        return result
    if isinstance(value, dict):
        for name, child in value.items():
            child_prefix = f"{prefix}.{name}" if prefix else str(name)
            result.update(flatten_numeric_fields(child, child_prefix, max_sequence_fields))
        return result
    if isinstance(value, (list, tuple)):
        for index, child in enumerate(value[:max_sequence_fields]):
            child_prefix = f"{prefix}[{index}]" if prefix else f"[{index}]"
            result.update(flatten_numeric_fields(child, child_prefix, max_sequence_fields))
        return result

    fields_getter = getattr(value, "get_fields_and_field_types", None)
    if callable(fields_getter):
        names = fields_getter().keys()
    else:
        names = (name.lstrip("_") for name in getattr(value, "__slots__", ()))
    for name in names:
        if not name or not hasattr(value, name):
            continue
        child_prefix = f"{prefix}.{name}" if prefix else name
        result.update(
            flatten_numeric_fields(getattr(value, name), child_prefix, max_sequence_fields)
        )
    return result


def resolve_numeric_field(message, field_path):
    current = message
    for name, index in FIELD_TOKEN_RE.findall(str(field_path)):
        if name:
            if isinstance(current, dict):
                if name not in current:
                    return None
                current = current[name]
            else:
                if not hasattr(current, name):
                    return None
                current = getattr(current, name)
        elif index:
            try:
                current = current[int(index)]
            except (IndexError, TypeError, KeyError):
                return None
    if isinstance(current, (str, bytes, bytearray, bool)):
        return None
    return finite_float(current)


def normalize_series(points):
    normalized = []
    for point in points:
        value = finite_float(point.get("value"))
        timestamp = finite_float(point.get("t"))
        if value is None or timestamp is None:
            continue
        normalized.append(
            {
                "t": timestamp,
                "value": value,
                "segment": point.get("segment", 0),
            }
        )
    normalized.sort(key=lambda point: point["t"])
    return normalized


def linear_series_slope(points):
    source = normalize_series(points)
    if len(source) < 2:
        return None
    mean_t = statistics.fmean(point["t"] for point in source)
    mean_value = statistics.fmean(point["value"] for point in source)
    denominator = sum((point["t"] - mean_t) ** 2 for point in source)
    if denominator <= 0.0:
        return None
    numerator = sum(
        (point["t"] - mean_t) * (point["value"] - mean_value)
        for point in source
    )
    return numerator / denominator


def _continuous_series_blocks(points, window_sec):
    source = normalize_series(points)
    by_segment = {}
    for point in source:
        by_segment.setdefault(point.get("segment", 0), []).append(point)

    blocks = []
    for segment, segment_points in by_segment.items():
        positive_deltas = [
            right["t"] - left["t"]
            for left, right in zip(segment_points, segment_points[1:])
            if right["t"] > left["t"]
        ]
        if positive_deltas:
            median_delta = statistics.median(positive_deltas)
            max_gap_sec = max(median_delta * 5.0, window_sec * 0.5)
        else:
            max_gap_sec = window_sec * 0.5

        current = []
        for point in segment_points:
            if current and point["t"] - current[-1]["t"] > max_gap_sec:
                blocks.append(
                    {"segment": segment, "points": current, "max_gap_sec": max_gap_sec}
                )
                current = []
            current.append(point)
        if current:
            blocks.append(
                {"segment": segment, "points": current, "max_gap_sec": max_gap_sec}
            )
    return blocks


def detect_steady_interval(
    points,
    window_sec=1.0,
    slope_threshold=0.02,
    min_abs_value=0.01,
    range_threshold=0.05,
):
    window_sec = finite_float(window_sec)
    slope_threshold = finite_float(slope_threshold)
    min_abs_value = finite_float(min_abs_value)
    range_threshold = finite_float(range_threshold)
    if window_sec is None or window_sec <= 0.0:
        raise ValueError("steady window_sec must be greater than 0")
    if slope_threshold is None or slope_threshold < 0.0:
        raise ValueError("steady slope_threshold must be a finite number >= 0")
    if min_abs_value is None or min_abs_value < 0.0:
        raise ValueError("steady min_abs_value must be a finite number >= 0")
    if range_threshold is None or range_threshold < 0.0:
        raise ValueError("steady range_threshold must be a finite number >= 0")

    candidates = []
    examined_windows = 0
    for block in _continuous_series_blocks(points, window_sec):
        block_points = block["points"]
        stable_windows = []
        for start_index, first in enumerate(block_points):
            target_end = first["t"] + window_sec
            end_index = start_index + 1
            while end_index < len(block_points) and block_points[end_index]["t"] < target_end:
                end_index += 1
            if end_index >= len(block_points):
                break
            window = block_points[start_index : end_index + 1]
            if window[-1]["t"] - window[0]["t"] < window_sec:
                continue
            examined_windows += 1
            if any(abs(point["value"]) < min_abs_value for point in window):
                continue
            values = [point["value"] for point in window]
            value_range = max(values) - min(values)
            if value_range > range_threshold:
                continue
            slope = linear_series_slope(window)
            if slope is None or abs(slope) > slope_threshold:
                continue
            stable_windows.append(
                {
                    "start": window[0]["t"],
                    "end": window[-1]["t"],
                    "slope": slope,
                    "value_range": value_range,
                }
            )

        merged = []
        for stable in stable_windows:
            if merged and stable["start"] <= merged[-1]["end"]:
                merged[-1]["end"] = max(merged[-1]["end"], stable["end"])
                merged[-1]["window_slopes"].append(stable["slope"])
                merged[-1]["window_ranges"].append(stable["value_range"])
            else:
                merged.append(
                    {
                        "start": stable["start"],
                        "end": stable["end"],
                        "window_slopes": [stable["slope"]],
                        "window_ranges": [stable["value_range"]],
                    }
                )
        for merged_interval in merged:
            selected = [
                point
                for point in block_points
                if merged_interval["start"] <= point["t"] <= merged_interval["end"]
            ]
            candidates.append(
                {
                    **merged_interval,
                    "segment": block["segment"],
                    "sample_count": len(selected),
                    "duration_sec": merged_interval["end"] - merged_interval["start"],
                    "slope": linear_series_slope(selected),
                    "value_range": max(point["value"] for point in selected)
                    - min(point["value"] for point in selected),
                    "mean_abs_value": statistics.fmean(abs(point["value"]) for point in selected),
                    "max_gap_sec": block["max_gap_sec"],
                }
            )

    if not candidates:
        return {
            "status": "not_found",
            "reason": "No non-zero interval met the steady slope and range thresholds.",
            "window_sec": window_sec,
            "slope_threshold": slope_threshold,
            "min_abs_value": min_abs_value,
            "range_threshold": range_threshold,
            "examined_windows": examined_windows,
            "candidate_count": 0,
        }

    selected = sorted(
        candidates,
        key=lambda item: (-item["duration_sec"], item["start"], -item["sample_count"]),
    )[0]
    return {
        "status": "ok",
        "start_time_sec": round(selected["start"], 9),
        "end_time_sec": round(selected["end"], 9),
        "duration_sec": round(selected["duration_sec"], 9),
        "segment": selected["segment"],
        "sample_count": selected["sample_count"],
        "slope": round(selected["slope"], 9) if selected["slope"] is not None else None,
        "value_range": round(selected["value_range"], 9),
        "mean_abs_value": round(selected["mean_abs_value"], 9),
        "window_sec": window_sec,
        "slope_threshold": slope_threshold,
        "min_abs_value": min_abs_value,
        "range_threshold": range_threshold,
        "max_gap_sec": round(selected["max_gap_sec"], 9),
        "examined_windows": examined_windows,
        "candidate_count": len(candidates),
    }


def filter_series_interval(points, start, end, segment=None):
    source = normalize_series(points)
    return [
        point
        for point in source
        if start <= point["t"] <= end
        and (segment is None or point.get("segment", 0) == segment)
    ]


def interpolate_series(points, target_times):
    source = normalize_series(points)
    if not source:
        return [None for _ in target_times]
    times = [point["t"] for point in source]
    values = [point["value"] for point in source]
    output = []
    for target in target_times:
        target_value = finite_float(target)
        if target_value is None or target_value < times[0] or target_value > times[-1]:
            output.append(None)
            continue
        index = bisect.bisect_left(times, target_value)
        if index < len(times) and times[index] == target_value:
            output.append(values[index])
            continue
        if index == 0 or index >= len(times):
            output.append(None)
            continue
        left_t, right_t = times[index - 1], times[index]
        left_v, right_v = values[index - 1], values[index]
        if right_t <= left_t:
            output.append(left_v)
            continue
        ratio = (target_value - left_t) / (right_t - left_t)
        output.append(left_v + ratio * (right_v - left_v))
    return output


def hold_series(points, target_times):
    source = normalize_series(points)
    if not source:
        return [None for _ in target_times]
    times = [point["t"] for point in source]
    values = [point["value"] for point in source]
    output = []
    for target in target_times:
        target_value = finite_float(target)
        if target_value is None or target_value < times[0]:
            output.append(None)
            continue
        index = bisect.bisect_right(times, target_value) - 1
        output.append(values[index] if index >= 0 else None)
    return output


def filter_matches(value, operator, threshold):
    parsed = finite_float(value)
    target = finite_float(threshold)
    if parsed is None or target is None or operator not in VALID_FILTER_OPERATORS:
        return False
    if operator == "gt":
        return parsed > target
    if operator == "gte":
        return parsed >= target
    if operator == "lt":
        return parsed < target
    if operator == "lte":
        return parsed <= target
    if operator == "eq":
        return math.isclose(parsed, target, rel_tol=1e-9, abs_tol=1e-12)
    if operator == "neq":
        return not math.isclose(parsed, target, rel_tol=1e-9, abs_tol=1e-12)
    if operator == "abs_gte":
        return abs(parsed) >= target
    return abs(parsed) <= target


def apply_condition(points, condition_points, operator, threshold):
    source = normalize_series(points)
    condition = normalize_series(condition_points)
    if not source or not condition:
        return []
    condition_times = [point["t"] for point in condition]
    condition_segments = []
    segment = -1
    active = False
    for condition_point in condition:
        matches = filter_matches(condition_point["value"], operator, threshold)
        if matches and not active:
            segment += 1
        active = matches
        condition_segments.append(segment if matches else None)

    filtered = []
    for point in source:
        condition_index = bisect.bisect_right(condition_times, point["t"]) - 1
        if condition_index < 0:
            continue
        point_segment = condition_segments[condition_index]
        if point_segment is not None:
            filtered.append({**point, "segment": point_segment})
    return filtered


def interpolate_matching_segments(points, target_points):
    source = normalize_series(points)
    targets = normalize_series(target_points)
    source_segments = {}
    target_segments = {}
    for point in source:
        source_segments.setdefault(point.get("segment", 0), []).append(point)
    for index, point in enumerate(targets):
        target_segments.setdefault(point.get("segment", 0), []).append((index, point))
    output = [None for _ in targets]
    for segment, indexed_targets in target_segments.items():
        segment_source = source_segments.get(segment, [])
        if not segment_source:
            continue
        values = interpolate_series(
            segment_source,
            [point["t"] for _index, point in indexed_targets],
        )
        for (index, _point), value in zip(indexed_targets, values):
            output[index] = value
    return targets, output


def comparison_stats(primary_points, secondary_points):
    primary = normalize_series(primary_points)
    secondary = normalize_series(secondary_points)
    if not primary or not secondary:
        return {
            "count": 0,
            "bias": None,
            "mae": None,
            "rmse": None,
            "correlation": None,
            "ratio_mean": None,
            "pairs": [],
        }
    primary, secondary_values = interpolate_matching_segments(secondary, primary)
    pairs = []
    for point, secondary_value in zip(primary, secondary_values):
        parsed = finite_float(secondary_value)
        if parsed is None:
            continue
        pairs.append({"t": point["t"], "primary": point["value"], "secondary": parsed})
    if not pairs:
        return {
            "count": 0,
            "bias": None,
            "mae": None,
            "rmse": None,
            "correlation": None,
            "ratio_mean": None,
            "pairs": [],
        }

    primary_values = [pair["primary"] for pair in pairs]
    secondary_values = [pair["secondary"] for pair in pairs]
    differences = [secondary - primary for primary, secondary in zip(primary_values, secondary_values)]
    ratios = [
        secondary / primary
        for primary, secondary in zip(primary_values, secondary_values)
        if abs(primary) > 1e-12
    ]
    primary_mean = statistics.fmean(primary_values)
    secondary_mean = statistics.fmean(secondary_values)
    numerator = sum(
        (primary - primary_mean) * (secondary - secondary_mean)
        for primary, secondary in zip(primary_values, secondary_values)
    )
    primary_energy = sum((value - primary_mean) ** 2 for value in primary_values)
    secondary_energy = sum((value - secondary_mean) ** 2 for value in secondary_values)
    denominator = math.sqrt(primary_energy * secondary_energy)
    correlation = numerator / denominator if denominator > 0.0 else None
    return {
        "count": len(pairs),
        "bias": round(statistics.fmean(differences), 9),
        "mae": round(statistics.fmean(abs(value) for value in differences), 9),
        "rmse": round(math.sqrt(statistics.fmean(value * value for value in differences)), 9),
        "correlation": round(correlation, 9) if correlation is not None else None,
        "ratio_mean": round(statistics.fmean(ratios), 9) if ratios else None,
        "pairs": pairs,
    }


def downsample(points, max_points=900):
    source = list(points)
    if len(source) <= max_points:
        return source
    step = max(1, math.ceil(len(source) / max_points))
    sampled = source[::step]
    if sampled[-1] != source[-1]:
        sampled.append(source[-1])
    return sampled


def import_rosbag_modules():
    try:
        from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise RuntimeError(
            "ROS2 Python modules are unavailable. Source /opt/ros/humble/setup.bash "
            "and the workspace install/setup.bash before reading a rosbag."
        ) from exc
    return StorageOptions, ConverterOptions, SequentialReader, deserialize_message, get_message


def open_reader(bag_path):
    StorageOptions, ConverterOptions, SequentialReader, _, _ = import_rosbag_modules()
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(Path(bag_path)), storage_id="sqlite3"),
        ConverterOptions("", ""),
    )
    return reader


def discover_bag_schema(bag_path):
    _, _, _, deserialize_message, get_message = import_rosbag_modules()
    reader = open_reader(bag_path)
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    pending = set(topic_types)
    fields_by_topic = {topic: [] for topic in topic_types}
    errors = {}
    message_types = {}
    for topic, type_name in topic_types.items():
        try:
            message_types[topic] = get_message(type_name)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            errors[topic] = str(exc)
            pending.discard(topic)

    while pending and reader.has_next():
        topic, data, _stamp = reader.read_next()
        if topic not in pending:
            continue
        try:
            message = deserialize_message(data, message_types[topic])
            fields_by_topic[topic] = sorted(flatten_numeric_fields(message))
        except (AttributeError, TypeError, ValueError) as exc:
            errors[topic] = str(exc)
        pending.discard(topic)

    topics = []
    for topic in sorted(topic_types):
        topics.append(
            {
                "topic": topic,
                "type": topic_types[topic],
                "fields": fields_by_topic.get(topic, []),
                "error": errors.get(topic),
            }
        )
    return {"topics": topics, "topic_count": len(topics)}


def read_numeric_series(bag_path, selections, start=None, end=None):
    _, _, _, deserialize_message, get_message = import_rosbag_modules()
    reader = open_reader(bag_path)
    bag_start_stamp = reader.get_metadata().starting_time.nanoseconds
    topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    topics = {selection["topic"] for selection in selections}
    missing_topics = sorted(topics - set(topic_types))
    if missing_topics:
        raise ValueError(f"Topics not found in rosbag: {', '.join(missing_topics)}")
    message_types = {topic: get_message(topic_types[topic]) for topic in topics}
    selections_by_topic = {}
    for selection in selections:
        selections_by_topic.setdefault(selection["topic"], []).append(selection)
    series = {selection["key"]: [] for selection in selections}
    last_condition_before_start = None

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in selections_by_topic:
            continue
        relative_time = (stamp - bag_start_stamp) * 1e-9
        if start is not None and relative_time < start:
            if topic in selections_by_topic:
                message = deserialize_message(data, message_types[topic])
                for selection in selections_by_topic[topic]:
                    if selection["key"] != "condition":
                        continue
                    value = resolve_numeric_field(message, selection["field"])
                    if value is not None:
                        last_condition_before_start = {"t": relative_time, "value": value}
            continue
        if end is not None and relative_time > end:
            continue
        message = deserialize_message(data, message_types[topic])
        for selection in selections_by_topic[topic]:
            value = resolve_numeric_field(message, selection["field"])
            if value is not None:
                series[selection["key"]].append({"t": relative_time, "value": value})
    if last_condition_before_start is not None:
        series["condition"].insert(0, last_condition_before_start)
    return series


def plot_data_url(signals, comparison=None):
    if not signals:
        return None
    try:
        import matplotlib
        from matplotlib import font_manager

        matplotlib.use("Agg")
        font_path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
        font_family = "DejaVu Sans"
        if font_path.exists():
            font_manager.fontManager.addfont(str(font_path))
            font_family = font_manager.FontProperties(fname=str(font_path)).get_name()
        matplotlib.rcParams.update(
            {
                "font.family": "sans-serif",
                "font.sans-serif": [font_family, "DejaVu Sans"],
                "axes.unicode_minus": False,
            }
        )
        import matplotlib.pyplot as plt
    except ImportError:
        return None

    colors = ("#176b87", "#c5653c", "#7a5b9e")
    fig, axis = plt.subplots(figsize=(12.5, 5.6))
    for index, signal in enumerate(signals):
        points = normalize_series(signal.get("points", []))
        if not points:
            continue
        segments = {}
        for point in points:
            segments.setdefault(point.get("segment", 0), []).append(point)
        for segment_index, segment_points in enumerate(segments.values()):
            axis.plot(
                [point["t"] for point in segment_points],
                [point["value"] for point in segment_points],
                label=(
                    f"{signal.get('alias') or signal.get('field')} [{signal.get('unit')}]"
                    if signal.get("unit")
                    else signal.get("alias") or signal.get("field")
                )
                if segment_index == 0
                else None,
                color=colors[index % len(colors)],
                linewidth=1.6,
            )
    axis.set_xlabel("Bag-relative time (s)")
    units = {signal.get("unit") for signal in signals if signal.get("unit")}
    axis.set_ylabel(f"Value ({next(iter(units))})" if len(units) == 1 else "Value (mixed units)")
    axis.grid(True, alpha=0.22)
    axis.legend(loc="best")
    title = "Rosbag numeric field calculation"
    if comparison and comparison.get("count"):
        title += f" | aligned pairs: {comparison['count']}"
    axis.set_title(title)
    fig.tight_layout()
    stream = io.BytesIO()
    fig.savefig(stream, format="png", dpi=150)
    plt.close(fig)
    encoded = base64.b64encode(stream.getvalue()).decode("ascii")
    return f"data:image/png;base64,{encoded}"


def calculate_bag(
    bag_path,
    signals,
    start=None,
    end=None,
    condition=None,
    derivation=None,
    steady=None,
):
    if not isinstance(signals, list) or not 1 <= len(signals) <= MAX_SIGNALS:
        raise ValueError(f"Select between 1 and {MAX_SIGNALS} signals")

    selections = []
    for index, signal in enumerate(signals):
        topic = str(signal.get("topic", "")).strip()
        field = str(signal.get("field", "")).strip()
        if not topic or not field:
            raise ValueError("Every signal requires a topic and numeric field")
        unit, _unit_definition = get_unit(signal.get("unit", "raw"))
        selections.append(
            {
                "key": f"signal_{index + 1}",
                "topic": topic,
                "field": field,
                "alias": str(signal.get("alias", "")).strip() or f"Signal {index + 1}",
                "unit": unit,
            }
        )

    condition_selection = None
    if condition:
        operator = str(condition.get("operator", "")).strip()
        threshold = finite_float(condition.get("value"))
        topic = str(condition.get("topic", "")).strip()
        field = str(condition.get("field", "")).strip()
        if operator not in VALID_FILTER_OPERATORS or threshold is None or not topic or not field:
            raise ValueError("Condition requires topic, field, operator, and finite value")
        condition_selection = {
            "key": "condition",
            "topic": topic,
            "field": field,
            "operator": operator,
            "value": threshold,
        }
        selections.append(condition_selection)

    steady_config = None
    steady_selection = None
    if steady:
        if not isinstance(steady, dict):
            raise ValueError("steady must be an object")
        mode = str(steady.get("mode", "auto")).strip() or "auto"
        if mode not in {"auto", "manual"}:
            raise ValueError("steady mode must be auto or manual")
        steady_config = {**steady, "mode": mode}
        if mode == "manual":
            steady_start = finite_float(steady.get("start"))
            steady_end = finite_float(steady.get("end"))
            if steady_start is None or steady_end is None or steady_start < 0.0:
                raise ValueError("manual steady mode requires finite start and end values >= 0")
            if steady_end <= steady_start:
                raise ValueError("manual steady end must be greater than start")
            steady_config.update({"start": steady_start, "end": steady_end})
        else:
            reference = steady.get("reference") or {}
            if not isinstance(reference, dict):
                raise ValueError("auto steady reference must be an object")
            topic = str(reference.get("topic", "")).strip()
            field = str(reference.get("field", "")).strip()
            unit, _unit_definition = get_unit(reference.get("unit", "m/s"))
            if not topic or not field:
                raise ValueError("auto steady mode requires a reference topic and field")
            steady_selection = {
                "key": "steady_reference",
                "topic": topic,
                "field": field,
                "alias": str(reference.get("alias", "")).strip() or "Steady reference",
                "unit": unit,
            }
            selections.append(steady_selection)

    raw_series = read_numeric_series(bag_path, selections, start=start, end=end)
    condition_points = raw_series.get("condition", []) if condition_selection else []
    if condition_selection and not condition_points:
        raise ValueError("The selected condition field has no numeric samples in or before the window")
    full_signal_points = []
    for selection in selections[: len(signals)]:
        points = raw_series.get(selection["key"], [])
        if condition_selection:
            points = apply_condition(
                points,
                condition_points,
                condition_selection["operator"],
                condition_selection["value"],
            )
        points = normalize_series(points)
        full_signal_points.append(points)

    steady_result = None
    if steady_config:
        if steady_config["mode"] == "auto":
            reference_points = raw_series.get("steady_reference", [])
            if condition_selection:
                reference_points = apply_condition(
                    reference_points,
                    condition_points,
                    condition_selection["operator"],
                    condition_selection["value"],
                )
            reference_points = normalize_series(reference_points)
            detection = detect_steady_interval(
                reference_points,
                window_sec=steady_config.get("window_sec", 1.0),
                slope_threshold=steady_config.get("slope_threshold", 0.02),
                min_abs_value=steady_config.get("min_abs_value", 0.01),
                range_threshold=steady_config.get("range_threshold", 0.05),
            )
            if detection["status"] != "ok":
                raise ValueError(
                    "Automatic steady interval was not found. "
                    "Adjust the thresholds or select manual mode."
                )
            full_signal_points = [
                filter_series_interval(
                    points,
                    detection["start_time_sec"],
                    detection["end_time_sec"],
                    segment=detection["segment"],
                )
                for points in full_signal_points
            ]
            steady_result = {
                **detection,
                "requested_mode": "auto",
                "effective_mode": "auto",
                "reference": steady_selection,
            }
        else:
            full_signal_points = [
                filter_series_interval(
                    points,
                    steady_config["start"],
                    steady_config["end"],
                )
                for points in full_signal_points
            ]
            steady_result = {
                "status": "ok",
                "requested_mode": "manual",
                "effective_mode": "manual",
                "start_time_sec": steady_config["start"],
                "end_time_sec": steady_config["end"],
                "duration_sec": round(steady_config["end"] - steady_config["start"], 9),
                "segment": None,
                "reference": None,
            }
        if not full_signal_points[0]:
            raise ValueError("The selected steady interval contains no signal A samples")
        steady_result["signal_sample_counts"] = [
            len(points) for points in full_signal_points
        ]

    result_signals = []
    for selection, points in zip(selections[: len(signals)], full_signal_points):
        result_signals.append(
            {
                **selection,
                "stats": series_stats(points),
                "stat_units": series_stat_units(selection["unit"]),
                "points": downsample(points),
                "raw_sample_count": len(points),
            }
        )

    comparison = None
    comparison_note = None
    if len(result_signals) == 2:
        unit_a, definition_a = get_unit(result_signals[0]["unit"])
        unit_b, definition_b = get_unit(result_signals[1]["unit"])
        if definition_a["dimension"] == definition_b["dimension"]:
            converted_b = [
                {
                    **point,
                    "value": convert_unit_value(point["value"], unit_b, unit_a),
                }
                for point in full_signal_points[1]
            ]
            comparison = comparison_stats(full_signal_points[0], converted_b)
            comparison["unit"] = unit_a
            comparison["compatible_units"] = True
            comparison["pairs"] = downsample(comparison["pairs"])
        else:
            comparison_note = (
                f"A({unit_a})와 B({unit_b})는 단위 차원이 달라 직접 비교 통계를 생략했습니다."
            )

    derived_signal = calculate_derived_signal(
        full_signal_points,
        selections[: len(signals)],
        derivation,
    )
    if derived_signal:
        full_derived_points = derived_signal.pop("_full_points")
        derived_for_plot = {**derived_signal, "points": full_derived_points}
        result_signals.append(derived_signal)
    else:
        derived_for_plot = None

    plot_signals = list(result_signals)
    if derived_for_plot:
        plot_signals[-1] = derived_for_plot

    return {
        "status": "ok",
        "bag_path": str(Path(bag_path)),
        "window": {"start": start, "end": end},
        "condition": condition_selection,
        "steady_window": steady_result,
        "signals": result_signals,
        "derivation": derived_signal.get("recipe") if derived_signal else None,
        "comparison": comparison,
        "comparison_note": comparison_note,
        "plot_image_data_url": plot_data_url(plot_signals, comparison),
    }
