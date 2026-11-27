"""Resize camera RGB into the frozen CHW KModel input layout."""


def build_rgb_resize(nn, np, source_wh, output_wh, pad_rows, packed=False):
    width, height = source_wh
    out_width, out_height = output_wh
    planar_format = nn.ai2d_format.NCHW_FMT
    source_format = nn.ai2d_format.RGB_packed if packed else planar_format
    source_shape = [1, height, width, 3] if packed else [1, 3, height, width]
    ai2d = nn.ai2d()
    ai2d.set_dtype(source_format, planar_format, np.uint8, np.uint8)
    ai2d.set_pad_param(True, [0, 0, 0, 0, pad_rows, pad_rows, 0, 0], 0, [114] * 3)
    ai2d.set_resize_param(True, nn.interp_method.tf_bilinear, nn.interp_mode.half_pixel)
    builder = ai2d.build(source_shape, [1, 3, out_height, out_width])
    return ai2d, builder


def ai2d_rgb_array(pixels, width, height, packed=False):
    if tuple(pixels.shape) != (height, width, 3):
        raise ValueError("Expected packed RGB HWC pixels at the calibrated size")
    if packed:
        return pixels.reshape((1, height, width, 3))
    return pixels.reshape((height * width, 3)).transpose().copy().reshape((1, 3, height, width))
