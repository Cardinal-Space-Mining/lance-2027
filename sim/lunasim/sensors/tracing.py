"""The native ray tracer (native/trace.cpp)."""

import ctypes as ct

from .. import native

C_INT, C_DOUBLE, C_POINTER = ct.c_int, ct.c_double, ct.c_void_p
LIB = native.load()
LIB.trace.argtypes = [
    C_INT,
    C_INT,
    C_INT,
    C_DOUBLE,
    C_DOUBLE,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_INT,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_INT,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,
    C_POINTER,  # structure nodes
    C_POINTER,  # structure triangles
    C_INT,  # lights that cast shadow rays
]
LIB.trace.restype = None
