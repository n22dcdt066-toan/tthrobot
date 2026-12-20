#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Minimal pure-Python ctypes wrapper around Rockchip librknnrt.so (v2.x).

Allows running .rknn models on any aarch64 Python version (e.g. ROS 2 Jazzy
Python 3.12) without requiring version-specific rknn-toolkit-lite2 wheels.
"""

from __future__ import annotations

import ctypes
from pathlib import Path
from typing import List, Tuple

import numpy as np

CORE_MASK_MAP = {
    'auto': 0,
    '0': 1,
    '1': 2,
    '2': 4,
    '0_1': 3,
    '0_1_2': 7,
    'all': 0xFFFF,
}

RKNN_MAX_DIMS = 16
RKNN_MAX_NAME_LEN = 256

RKNN_QUERY_IN_OUT_NUM = 0
RKNN_QUERY_INPUT_ATTR = 1
RKNN_QUERY_OUTPUT_ATTR = 2

RKNN_TENSOR_UINT8 = 3
RKNN_TENSOR_NHWC = 1


class RknnInputOutputNum(ctypes.Structure):
    _fields_ = [
        ('n_input', ctypes.c_uint32),
        ('n_output', ctypes.c_uint32),
    ]


class RknnTensorAttr(ctypes.Structure):
    _fields_ = [
        ('index', ctypes.c_uint32),
        ('n_dims', ctypes.c_uint32),
        ('dims', ctypes.c_uint32 * RKNN_MAX_DIMS),
        ('name', ctypes.c_char * RKNN_MAX_NAME_LEN),
        ('n_elems', ctypes.c_uint32),
        ('size', ctypes.c_uint32),
        ('fmt', ctypes.c_int),
        ('type', ctypes.c_int),
        ('qnt_type', ctypes.c_int),
        ('fl', ctypes.c_int8),
        ('zp', ctypes.c_int32),
        ('scale', ctypes.c_float),
        ('w_stride', ctypes.c_uint32),
        ('size_with_stride', ctypes.c_uint32),
        ('pass_through', ctypes.c_uint8),
        ('h_stride', ctypes.c_uint32),
    ]


class RknnInput(ctypes.Structure):
    _fields_ = [
        ('index', ctypes.c_uint32),
        ('buf', ctypes.c_void_p),
        ('size', ctypes.c_uint32),
        ('pass_through', ctypes.c_uint8),
        ('type', ctypes.c_int),
        ('fmt', ctypes.c_int),
    ]


class RknnOutput(ctypes.Structure):
    _fields_ = [
        ('want_float', ctypes.c_uint8),
        ('is_prealloc', ctypes.c_uint8),
        ('index', ctypes.c_uint32),
        ('buf', ctypes.c_void_p),
        ('size', ctypes.c_uint32),
    ]


class RKNNRunner:
    """Thin ctypes runner for single-input, multi-output RKNN models on RK3588."""

    def __init__(
        self,
        model_path: str | Path,
        lib_path: str | Path,
        core_mask: str = '0_1_2',
    ) -> None:
        self._lib = None
        self._ctx = ctypes.c_uint64(0)
        self._initialized = False
        self._model_bytes: bytes = b''

        model_file = Path(model_path)
        lib_file = Path(lib_path)
        if not model_file.is_file():
            raise FileNotFoundError(f'RKNN model not found: {model_file}')
        if not lib_file.is_file():
            raise FileNotFoundError(f'librknnrt.so not found: {lib_file}')
        if core_mask not in CORE_MASK_MAP:
            raise ValueError(
                f'Invalid core_mask "{core_mask}", expected one of {tuple(CORE_MASK_MAP)}'
            )

        lib = ctypes.CDLL(str(lib_file), mode=ctypes.RTLD_GLOBAL)
        lib.rknn_init.argtypes = [
            ctypes.POINTER(ctypes.c_uint64),
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
        ]
        lib.rknn_init.restype = ctypes.c_int

        lib.rknn_set_core_mask.argtypes = [ctypes.c_uint64, ctypes.c_int]
        lib.rknn_set_core_mask.restype = ctypes.c_int

        lib.rknn_query.argtypes = [
            ctypes.c_uint64,
            ctypes.c_int,
            ctypes.c_void_p,
            ctypes.c_uint32,
        ]
        lib.rknn_query.restype = ctypes.c_int

        lib.rknn_inputs_set.argtypes = [
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.POINTER(RknnInput),
        ]
        lib.rknn_inputs_set.restype = ctypes.c_int

        lib.rknn_run.argtypes = [ctypes.c_uint64, ctypes.c_void_p]
        lib.rknn_run.restype = ctypes.c_int

        lib.rknn_outputs_get.argtypes = [
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.POINTER(RknnOutput),
            ctypes.c_void_p,
        ]
        lib.rknn_outputs_get.restype = ctypes.c_int

        lib.rknn_outputs_release.argtypes = [
            ctypes.c_uint64,
            ctypes.c_uint32,
            ctypes.POINTER(RknnOutput),
        ]
        lib.rknn_outputs_release.restype = ctypes.c_int

        lib.rknn_destroy.argtypes = [ctypes.c_uint64]
        lib.rknn_destroy.restype = ctypes.c_int

        self._lib = lib
        self._model_bytes = model_file.read_bytes()
        buf = ctypes.c_char_p(self._model_bytes)

        ret = lib.rknn_init(
            ctypes.byref(self._ctx),
            buf,
            ctypes.c_uint32(len(self._model_bytes)),
            ctypes.c_uint32(0),
            None,
        )
        if ret != 0:
            raise RuntimeError(f'rknn_init failed (ret={ret}) for {model_file}')
        self._initialized = True

        ret = lib.rknn_set_core_mask(self._ctx, ctypes.c_int(CORE_MASK_MAP[core_mask]))
        if ret != 0:
            self.release()
            raise RuntimeError(f'rknn_set_core_mask({core_mask}) failed (ret={ret})')

        io_num = RknnInputOutputNum()
        ret = lib.rknn_query(
            self._ctx,
            RKNN_QUERY_IN_OUT_NUM,
            ctypes.byref(io_num),
            ctypes.sizeof(io_num),
        )
        if ret != 0:
            self.release()
            raise RuntimeError(f'rknn_query(IN_OUT_NUM) failed (ret={ret})')

        self.n_input: int = int(io_num.n_input)
        self.n_output: int = int(io_num.n_output)

        self.input_shapes: List[Tuple[int, ...]] = []
        for idx in range(self.n_input):
            attr = RknnTensorAttr(index=idx)
            ret = lib.rknn_query(
                self._ctx, RKNN_QUERY_INPUT_ATTR, ctypes.byref(attr), ctypes.sizeof(attr)
            )
            if ret != 0:
                self.release()
                raise RuntimeError(f'rknn_query(INPUT_ATTR[{idx}]) failed (ret={ret})')
            self.input_shapes.append(tuple(int(d) for d in attr.dims[: attr.n_dims]))

        self.output_shapes: List[Tuple[int, ...]] = []
        self.output_names: List[str] = []
        for idx in range(self.n_output):
            attr = RknnTensorAttr(index=idx)
            ret = lib.rknn_query(
                self._ctx, RKNN_QUERY_OUTPUT_ATTR, ctypes.byref(attr), ctypes.sizeof(attr)
            )
            if ret != 0:
                self.release()
                raise RuntimeError(f'rknn_query(OUTPUT_ATTR[{idx}]) failed (ret={ret})')
            self.output_shapes.append(tuple(int(d) for d in attr.dims[: attr.n_dims]))
            self.output_names.append(attr.name.decode('utf-8', errors='replace'))

        self._outputs_arr = (RknnOutput * self.n_output)()
        for idx in range(self.n_output):
            self._outputs_arr[idx].want_float = 1
            self._outputs_arr[idx].is_prealloc = 0
            self._outputs_arr[idx].index = idx

    def __enter__(self) -> 'RKNNRunner':
        return self

    def __exit__(self, _exc_type, _exc, _tb) -> None:
        self.release()

    def infer_nhwc_uint8(self, img_rgb_nhwc: np.ndarray) -> List[np.ndarray]:
        """Run inference on an RGB uint8 NHWC image ((H, W, 3) or (1, H, W, 3))."""
        if not self._initialized or self._lib is None:
            raise RuntimeError('RKNNRunner is already released')

        arr = np.asarray(img_rgb_nhwc, dtype=np.uint8)
        if arr.ndim == 3:
            arr = np.expand_dims(arr, axis=0)
        if arr.ndim != 4 or arr.shape[0] != 1 or arr.shape[3] != 3:
            raise ValueError(f'Expected NHWC (1, H, W, 3) image, got shape {arr.shape}')
        if not arr.flags['C_CONTIGUOUS']:
            arr = np.ascontiguousarray(arr)

        inp = RknnInput(
            index=0,
            buf=arr.ctypes.data,
            size=arr.nbytes,
            pass_through=0,
            type=RKNN_TENSOR_UINT8,
            fmt=RKNN_TENSOR_NHWC,
        )
        ret = self._lib.rknn_inputs_set(self._ctx, 1, ctypes.byref(inp))
        if ret != 0:
            raise RuntimeError(f'rknn_inputs_set failed (ret={ret})')

        ret = self._lib.rknn_run(self._ctx, None)
        if ret != 0:
            raise RuntimeError(f'rknn_run failed (ret={ret})')

        for idx in range(self.n_output):
            self._outputs_arr[idx].buf = None
            self._outputs_arr[idx].size = 0

        ret = self._lib.rknn_outputs_get(
            self._ctx, self.n_output, self._outputs_arr, None
        )
        if ret != 0:
            raise RuntimeError(f'rknn_outputs_get failed (ret={ret})')

        try:
            results: List[np.ndarray] = []
            for idx in range(self.n_output):
                out_info = self._outputs_arr[idx]
                n_floats = int(out_info.size) // 4
                buf_type = ctypes.c_float * n_floats
                c_arr = buf_type.from_address(out_info.buf)
                np_arr = np.ctypeslib.as_array(c_arr).copy()
                results.append(np_arr.reshape(self.output_shapes[idx]))
            return results
        finally:
            self._lib.rknn_outputs_release(self._ctx, self.n_output, self._outputs_arr)

    def release(self) -> None:
        """Destroy the underlying RKNN runtime context."""
        if self._initialized and self._lib is not None:
            self._lib.rknn_destroy(self._ctx)
            self._initialized = False
            self._ctx = ctypes.c_uint64(0)
            self._model_bytes = b''
