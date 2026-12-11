"""
CLI query & verification tool for the Level 2 Engineering Black Box.

Usage:
  python candidate/black-box/lookup.py --summary
  python candidate/black-box/lookup.py --status CONTRADICTED
  python candidate/black-box/lookup.py --query speedScale
  python candidate/black-box/lookup.py --self-test
"""

from __future__ import annotations

import argparse
import json
import tempfile
from pathlib import Path
from typing import Any, Dict, List

DEFAULT_HANDOVER_PATH = Path(__file__).resolve().with_name("handover.json")


def load_handover(path: Path = DEFAULT_HANDOVER_PATH) -> Dict[str, Any]:
    """Safely load handover.json with graceful handling of missing or corrupted files."""
    if not path.exists():
        raise FileNotFoundError(f"Black Box file missing: {path}")
    raw = path.read_text(encoding="utf-8")
    data = json.loads(raw)
    if not isinstance(data, dict) or "verifiedFacts" not in data or "contradictedOrOutdatedClaims" not in data:
        raise ValueError(f"Invalid Black Box schema in {path}")
    return data


def search_records(
    data: Dict[str, Any],
    query: str = "",
    status: str = "",
) -> List[Dict[str, Any]]:
    records: List[Dict[str, Any]] = []
    records.extend(data.get("verifiedFacts", []))
    records.extend(data.get("contradictedOrOutdatedClaims", []))
    records.extend(data.get("workcellChanges", []))
    records.extend(data.get("openQuestions", []))

    q_lower = query.lower().strip()
    s_upper = status.upper().strip()
    hits: List[Dict[str, Any]] = []
    for rec in records:
        if s_upper and str(rec.get("status", "")).upper() != s_upper:
            continue
        if q_lower and q_lower not in json.dumps(rec).lower():
            continue
        hits.append(rec)
    return hits


def run_self_test() -> None:
    # 1. Valid load
    data = load_handover(DEFAULT_HANDOVER_PATH)
    assert len(data["verifiedFacts"]) >= 6
    assert len(data["contradictedOrOutdatedClaims"]) >= 4
    assert len(search_records(data, query="MC-412")) >= 3
    assert len(search_records(data, status="CONTRADICTED")) >= 1

    # 2. Missing file handling
    missing_caught = False
    try:
        load_handover(Path("candidate/black-box/does_not_exist.json"))
    except FileNotFoundError:
        missing_caught = True
    assert missing_caught

    # 3. Corrupted JSON handling
    corrupt_caught = False
    with tempfile.TemporaryDirectory() as tmp:
        bad = Path(tmp) / "corrupt.json"
        bad.write_text("{not valid json", encoding="utf-8")
        try:
            load_handover(bad)
        except json.JSONDecodeError:
            corrupt_caught = True
    assert corrupt_caught

    print("[black-box] Self-test PASSED (valid load, query, missing-file, corrupt-JSON handling).")


def main() -> None:
    parser = argparse.ArgumentParser(description="ATLAS-6R Black Box Handover Lookup")
    parser.add_argument("--summary", action="store_true", help="Print executive handover summary")
    parser.add_argument("--query", default="", help="Filter records by keyword")
    parser.add_argument("--status", default="", help="Filter records by status (VERIFIED, OUTDATED, CONTRADICTED, MISDIAGNOSED)")
    parser.add_argument("--self-test", action="store_true", help="Run integrity and error-handling tests")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    data = load_handover(DEFAULT_HANDOVER_PATH)
    if args.summary or (not args.query and not args.status):
        print(f"=== {data['system']} ===")
        print(f"Verified Facts: {len(data['verifiedFacts'])} | Debunked Claims: {len(data['contradictedOrOutdatedClaims'])}")
        print("\nNext Actions:")
        for idx, act in enumerate(data.get("nextActions", []), 1):
            print(f"  {idx}. {act}")
        return

    hits = search_records(data, query=args.query, status=args.status)
    print(json.dumps(hits, indent=2))


if __name__ == "__main__":
    main()
