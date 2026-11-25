"""Keep representative RGB and an indexed exact replay for generated episodes."""

from campaign_ledger import digest, read_json, write_json


def retain(out, case):
    out = out.resolve()
    protected = {"texture.png", "qr-at-arrival.png", "finish-overhead.png"}
    dataset = out / "dataset.json"
    if dataset.is_file():
        for row in read_json(dataset)["frames"]:
            protected.update((row["rgb"], row["mask"]))
    images = sorted(out.rglob("*.png"))
    process = [path for path in images if path.is_relative_to(out / "actions")]
    if process:
        positions = {round(i * (len(process) - 1) / 7) for i in range(8)}
        protected.update(process[index].relative_to(out).as_posix() for index in positions)
    entries = []
    remove = []
    for path in images:
        rel = path.relative_to(out).as_posix()
        kept = rel in protected
        entries.append({"path": rel, "sha256": digest(path), "bytes": path.stat().st_size, "retained": kept})
        if not kept:
            remove.append(path)
    write_json(out / "frame-index.json", {
        "case": case["key"], "source": "Same case.json, weights and code in the campaign manifest",
        "frames": entries, "omitted_bytes": sum(row["bytes"] for row in entries if not row["retained"]),
    })
    for path in remove:
        # Paths were enumerated under this unpublished episode. Only generated
        # PNGs are pruned, after their hashes and replay keys are durable.
        path.resolve().relative_to(out)
        path.unlink()
