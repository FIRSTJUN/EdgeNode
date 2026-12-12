"""D의 불변 GEOS 도형에서 기존 envelope와 같은 좌표 극값을 읽는다."""
import ctypes
from shapely.geos import lgeos

_names=('GEOSGeom_getXMin_r','GEOSGeom_getYMin_r','GEOSGeom_getXMax_r','GEOSGeom_getYMax_r')
_functions=[]
for _name in _names:
    _function=getattr(lgeos._lgeos,_name,None)
    if _function is None:
        _functions=[];break
    _function.argtypes=[ctypes.c_void_p,ctypes.c_void_p,ctypes.POINTER(ctypes.c_double)]
    _function.restype=ctypes.c_int
    _functions.append(_function)
BASIS='DIRECT_GEOS_COORDINATE_EXTREMA_V1'if _functions else'ORIGINAL_ENVELOPE_BOUNDS'


def bounds(shape):
    if not _functions:return shape.bounds
    values=[]
    for function in _functions:
        value=ctypes.c_double()
        if function(lgeos.geos_handle,shape._geom,ctypes.byref(value))!=1:return shape.bounds
        values.append(value.value)
    return tuple(values)
