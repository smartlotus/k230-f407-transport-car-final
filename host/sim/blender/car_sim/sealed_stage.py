"""Register a sealed evaluation once and verify its selected weights on readback."""

from campaign_ledger import digest, identity, read_json, supervisor_lock, write_json


def selected_road(episode):
    report = read_json(episode / "model-comparison.json")
    if report["road"] == "KEEP_BASELINE":
        return None
    if report["road"] != "PROMOTE_CANDIDATE":
        raise ValueError("Road selection remains provisional")
    candidate = episode / "adapter" / "candidate.npz"
    if digest(candidate) != report["candidate"]["sha256"]:
        raise ValueError("Selected road weight differs from the comparison receipt")
    return candidate


def open_once(campaign, manifest_id, specs):
    fixtures = [spec["case"] for spec in specs.values() if spec["worker"] == "locked_rounds"]
    if not fixtures:
        raise ValueError("No sealed fixtures reserved")
    seal = identity(fixtures)
    opening = {"campaign": campaign.name, "manifest_id": manifest_id, "sealed_fixture_sha256": seal}
    with supervisor_lock(campaign.parent / "sealed" / seal):
        target = campaign.parent / "sealed" / seal / "opening.json"
        if target.is_file():
            if read_json(target) != opening:
                raise ValueError("Sealed fixture set already opened under a different campaign contract")
        else:
            write_json(target, opening)
    return seal
