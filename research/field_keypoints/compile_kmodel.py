"""Compile the heatmap for K230, then compare nncase Simulator with Torch on held-out RGB."""

import argparse
import importlib.metadata
import importlib.util
import os
from pathlib import Path

import cv2
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from data import HEIGHT, WIDTH, data_arguments, decode, load_data, warp_train
from train import HeatmapNet, NC, extract_pred, file_sha, score, tensor, write_json


class Uint8Input(nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, image):
        return self.model(image.float()/255.)


def npu_tensor(rgb):
    return np.ascontiguousarray(rgb.transpose(2,0,1)[None])


def pack_logits(values):
    logits = torch.from_numpy(np.stack(values))
    prob = logits[:,:NC].sigmoid()
    peaks = prob == F.max_pool2d(prob,3,stride=1,padding=1)
    return prob.numpy(),peaks.numpy(),logits[:,NC:].clamp(-.6,.6).numpy()


def main():
    args_parser = argparse.ArgumentParser(description=__doc__)
    data_arguments(args_parser)
    args_parser.add_argument("--run",required=True,type=Path)
    args_parser.add_argument("--out",required=True,type=Path)
    args = args_parser.parse_args()
    torch.set_num_threads(4)
    cv2.setNumThreads(1)
    out = args.out.resolve()
    out.mkdir(parents=True,exist_ok=False)
    weights = torch.load(args.run/"best.pt",map_location="cpu",weights_only=True)
    model = HeatmapNet().eval()
    model.load_state_dict(weights["model"])
    mask, anchors, kinds, (images, points, metadata), _ = load_data(args)
    train = [i for i,r in enumerate(metadata) if r["split"] == "train"]
    calibration = images[train[::5]]
    # Synthetic members come from the training distribution, using a new fixed seed.
    extra,_ = warp_train(decode(args.preview.read_bytes(),cv2.IMREAD_COLOR),mask,anchors,kinds,48,3701+17)
    calibration = np.concatenate((calibration,extra))
    onnx = out/"field_heatmap_uint8.onnx"
    shape = [1,3,HEIGHT,WIDTH]
    torch.onnx.export(Uint8Input(model).eval(),torch.zeros(shape,dtype=torch.uint8),str(onnx),
                      input_names=["rgb_uint8"],output_names=["heatmap_offsets"],opset_version=13,dynamo=False)

    plugin = str(Path(importlib.util.find_spec("_nncase").origin).parent)
    os.environ["NNCASE_PLUGIN_PATH"] = plugin
    os.environ["PATH"] = plugin+os.pathsep+os.environ.get("PATH","")
    dll = os.add_dll_directory(plugin) if os.name == "nt" else None
    try:
        import nncase
        versions = {key:importlib.metadata.version(key) for key in ("nncase","nncase-kpu")}
        if set(versions.values()) != {"2.11.0"}:
            raise ValueError("Use the same compiler pin as the existing K230 camera projects")
        os.chdir(out)
        opts = nncase.CompileOptions()
        opts.target = "k230"
        opts.preprocess = False
        opts.input_type = "uint8"
        opts.input_shape = shape
        opts.shape_bucket_enable = False
        opts.dump_ir, opts.dump_asm = False,False
        opts.dump_dir = str(out/"dump")
        compiler = nncase.Compiler(opts)
        compiler.import_onnx(onnx.read_bytes(),nncase.ImportOptions())
        ptq = nncase.PTQTensorOptions()
        ptq.samples_count = len(calibration)
        ptq.calibrate_method, ptq.quant_type, ptq.w_quant_type = "NoClip","int16","uint8"
        ptq.set_tensor_data([[npu_tensor(x)] for x in calibration])
        compiler.use_ptq(ptq)
        compiler.compile()
        blob = compiler.gencode_tobytes()
        artifact = out/"field_heatmap.kmodel"
        artifact.write_bytes(blob)

        sim = nncase.Simulator()
        sim.load_model(blob)
        test = [i for i,r in enumerate(metadata) if r["split"] == "test"]
        obtained = []
        for j,i in enumerate(test,1):
            x = npu_tensor(images[i])
            sim.set_input_tensor(0,nncase.RuntimeTensor.from_numpy(x))
            sim.run()
            y = sim.get_output_tensor(0).to_numpy().copy()
            if y.shape != (1,3*NC,HEIGHT//4,WIDTH//4) or not np.isfinite(y).all():
                raise ValueError("K230 output shape or values differ")
            obtained.append(y[0])
            if j % 50 == 0:
                print(f"Evaluated {j}/{len(test)} K230 Simulator frames",flush=True)
        with torch.inference_mode():
            reference = torch.cat([model(tensor(images[test[i:i+32]])) for i in range(0,len(test),32)]).numpy()
        threshold = weights["threshold"]
        cpu = score(extract_pred(pack_logits(reference),threshold),points[test],kinds)
        k230 = score(extract_pred(pack_logits(obtained),threshold),points[test],kinds)
        delta = abs(reference-np.asarray(obtained))
        status = "PASS" if k230["f1"] >= cpu["f1"]-.04 and k230["precision"] >= cpu["precision"]-.06 else "HOLD"
        result = dict(status=status,compiler=versions,input_type="uint8 RGB NCHW",input_shape=shape,
                      normalization="Cast to float and divide by 255 in graph",output_type="float32 logits/pixel offsets",
                      artifact_sha256=file_sha(artifact),onnx_uint8_sha256=file_sha(onnx),
                      artifact_bytes=len(blob),heldout_frames=len(test),threshold=threshold,
                      calibration_frames={"blender_train":100,"warp_train":48},
                      logit_mae=float(delta.mean()),logit_max_abs=float(delta.max()),
                      torch=cpu,kmodel_simulator=k230,native_k230="NOT_RUN")
        write_json(out/"kmodel-evaluation.json",result)
        print(status,"Torch F1",cpu["f1"],"KModel Simulator F1",k230["f1"],flush=True)
    finally:
        if dll is not None:
            dll.close()


if __name__ == "__main__":
    main()
