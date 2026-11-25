"""Export the selected heatmap checkpoint with a fixed K230-oriented tensor contract."""

import argparse
from pathlib import Path
import time

import numpy as np
import onnx
import onnxruntime as ort
import torch

from data import HEIGHT, WIDTH
from train import HeatmapNet, file_sha, write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run",type=Path)
    args = parser.parse_args()
    torch.set_num_threads(4)
    weights = torch.load(args.run/"best.pt",map_location="cpu",weights_only=True)
    model = HeatmapNet().eval()
    model.load_state_dict(weights["model"])
    export = args.run/"field_heatmap.onnx"
    dummy = torch.zeros(1,3,HEIGHT,WIDTH)
    torch.onnx.export(model,dummy,str(export),input_names=["rgb"],output_names=["heatmap_offsets"],
                      opset_version=13,dynamo=False)
    onnx.checker.check_model(str(export))
    options = ort.SessionOptions()
    options.intra_op_num_threads = 4
    runtime = ort.InferenceSession(str(export),options,providers=["CPUExecutionProvider"])
    rng = np.random.default_rng(3708)
    max_error = 0.
    times = []
    with torch.inference_mode():
        for i in range(12):
            sample = rng.uniform(0,1,size=dummy.shape).astype(np.float32)
            started = time.perf_counter()
            actual = runtime.run(None,{"rgb":sample})[0]
            times.append(1000*(time.perf_counter()-started))
            expected = model(torch.from_numpy(sample)).numpy()
            np.testing.assert_allclose(actual,expected,rtol=.0001,atol=.00015)
            max_error = max(max_error,float(np.max(np.abs(actual-expected))))
    report = dict(status="PASS",opset=13,sha256=file_sha(export),cases=len(times),
                  input_shape=list(dummy.shape),output_shape=list(actual.shape),
                  max_logit_abs_error=max_error,host_ort_median_ms=float(np.median(times[1:])))
    write_json(args.run/"onnx-export.json",report)
    print(report,flush=True)


if __name__ == "__main__":
    main()
