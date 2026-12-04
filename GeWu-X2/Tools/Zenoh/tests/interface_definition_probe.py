"""Compare local ROS definitions and Unity constants with the captured SDK contract."""
import argparse
import json
from pathlib import Path
import re


def schema(lines):
    result = []
    for line in lines:
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        left, separator, value = line.partition("=")
        left = " ".join(left.split())
        if separator:
            value = value.strip()
            try:
                value = str(int(value, 0))
            except ValueError:
                pass
        result.append(left + ("=" + value if separator else ""))
    return result


def check_binding(fields, path):
    if not path.exists():
        return ["missing binding: " + str(path)]
    content = path.read_text(encoding="utf-8-sig")
    constants = dict(re.findall(r"public const \w+ (\w+)\s*=\s*([^;]+);", content))
    errors = []
    expected = []
    primitive = {
        "uint8": "byte", "int32": "int", "uint32": "uint",
        "int64": "long", "float64": "double", "bool": "bool", "string": "string",
    }
    for field in fields:
        if "=" in field:
            left, value = field.split("=", 1)
            name = left.split()[1]
            if constants.get(name) != value:
                errors.append("constant: " + name)
            continue
        ros_type, name = field.split()
        base = ros_type.split("[", 1)[0].split("/")[-1]
        cs_type = primitive.get(base, base + "Msg") + ("[]" if "[" in ros_type else "")
        expected.append((cs_type, name))
        fixed = re.search(r"\[(\d+)\]", ros_type)
        if fixed and not re.search(
                rf"this\.{name}\s*=\s*new\s+\w+\[{fixed[1]}\]", content):
            errors.append("fixed array initialization: " + name)
    actual = [
        (cs_type.split(".")[-1], name)
        for cs_type, name in re.findall(r"^\s*public ([\w.\[\]]+) (\w+);", content, re.MULTILINE)
    ]
    if actual != expected:
        errors.append("field types/order")
    names = [name for _, name in expected]
    serialize = re.search(r"public override void SerializeTo[^{}]+\{(.*?)\n\s*\}", content, re.DOTALL)
    if serialize is None or re.findall(r"serializer\.Write\(this\.(\w+)\)", serialize[1]) != names:
        errors.append("serialization order")
    deserialize = re.search(r"private \w+\(MessageDeserializer[^{}]+\{(.*?)\n\s*\}", content, re.DOTALL)
    if deserialize is None:
        errors.append("missing deserializer")
    else:
        read_names = [
            first or second for first, second in re.findall(
                r"this\.(\w+)\s*=[^;]*Deserialize|deserializer\.Read\(out this\.(\w+)",
                deserialize[1])
        ]
        if read_names != names:
            errors.append("deserialization order")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[4]
    source = root / "example/ros2_ws/src/aimdk_msgs/source/sdk-contract.json"
    contract = json.loads(source.read_text(encoding="utf-8"))
    bindings = root / "unity/Assets/Scripts/Generated/RosMessages/Aimdk"
    report = {"passed": False, "sdk_archive_sha256": contract["sdk_archive_sha256"], "definitions": []}
    for definition in contract["definitions"]:
        local = root / definition["local_path"]
        expected = schema(definition["sdk_fields"])
        actual = schema(local.read_text(encoding="utf-8-sig").splitlines()) if local.exists() else None
        kind = local.suffix[1:]
        if kind == "msg":
            errors = check_binding(expected, bindings / "msg" / (local.stem + "Msg.cs"))
        else:
            split = expected.index("---")
            errors = check_binding(expected[:split], bindings / "srv" / (local.stem + "Request.cs"))
            errors += check_binding(expected[split + 1:], bindings / "srv" / (local.stem + "Response.cs"))
        report["definitions"].append({
            "path": definition["local_path"], "sdk_schema_matches": actual == expected,
            "unity_binding_errors": errors,
        })
    report["passed"] = all(
        item["sdk_schema_matches"] and not item["unity_binding_errors"]
        for item in report["definitions"])
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    if not report["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
