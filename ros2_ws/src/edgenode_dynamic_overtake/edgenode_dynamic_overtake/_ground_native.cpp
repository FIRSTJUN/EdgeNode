#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

// 지면 seed의 원래 순서를 보존하는 반경 내 원본점 존재 검사.
// 경계의 부동소수점 경쟁은 -1로 돌려 원래 SciPy 검색으로 판정한다.
using Key=std::array<int64_t,2>;
struct Hash {
    size_t operator()(const Key& k)const {
        return std::hash<int64_t>{}(k[0])^(std::hash<int64_t>{}(k[1])+0x9e3779b9u);
    }
};
static PyObject* membership(PyObject*,PyObject* args) {
    PyObject *selected,*ground;double radius;
    if(!PyArg_ParseTuple(args,"OOd",&selected,&ground,&radius))return nullptr;
    if(!std::isfinite(radius)||radius<1e-6||radius>1e4){
        PyErr_SetString(PyExc_ValueError,"지원되는 유한 반경이 필요함");return nullptr;
    }
    Py_buffer a,b;
    if(PyObject_GetBuffer(selected,&a,PyBUF_CONTIG_RO|PyBUF_FORMAT|PyBUF_ND)<0)return nullptr;
    if(PyObject_GetBuffer(ground,&b,PyBUF_CONTIG_RO|PyBUF_FORMAT|PyBUF_ND)<0){PyBuffer_Release(&a);return nullptr;}
    auto valid=[](const Py_buffer& p){return p.ndim==2&&p.shape[1]==2&&p.itemsize==8&&p.format&&p.format[0]=='d';};
    if(!valid(a)||!valid(b)){
        PyBuffer_Release(&a);PyBuffer_Release(&b);PyErr_SetString(PyExc_ValueError,"연속 float64 Nx2가 필요함");return nullptr;
    }
    const auto* xy=static_cast<const double*>(a.buf);const auto* seeds=static_cast<const double*>(b.buf);
    const auto n=a.shape[0],m=b.shape[0];double scale=std::max(1.,radius*radius);
    for(Py_ssize_t i=0;i<2*n;++i){
        if(!std::isfinite(xy[i])||std::abs(xy[i])>1e4){PyBuffer_Release(&a);PyBuffer_Release(&b);PyErr_SetString(PyExc_ValueError,"유한 지원 좌표가 필요함");return nullptr;}
        scale=std::max(scale,xy[i]*xy[i]);
    }
    for(Py_ssize_t i=0;i<2*m;++i){
        if(!std::isfinite(seeds[i])||std::abs(seeds[i])>1e4){PyBuffer_Release(&a);PyBuffer_Release(&b);PyErr_SetString(PyExc_ValueError,"유한 지원 seed가 필요함");return nullptr;}
        scale=std::max(scale,seeds[i]*seeds[i]);
    }
    const double limit=radius*radius,tolerance=64*std::numeric_limits<double>::epsilon()*scale;
    std::unordered_map<Key,std::vector<Py_ssize_t>,Hash> cells;cells.reserve(n);
    auto key=[radius](const double* p){return Key{int64_t(std::floor(p[0]/radius)),int64_t(std::floor(p[1]/radius))};};
    for(Py_ssize_t i=0;i<n;++i)cells[key(xy+2*i)].push_back(i);
    PyObject* result=PyList_New(m);
    if(!result){PyBuffer_Release(&a);PyBuffer_Release(&b);return nullptr;}
    for(Py_ssize_t i=0;i<m;++i){
        auto cell=key(seeds+2*i);int state=0;
        // 같은 셀부터 검사하며, 반경 경계의 셀 반올림도 바깥쪽 한 셀로 포함한다.
        for(int ring=0;ring<=2&&state!=1;++ring){
            for(int dx=-ring;dx<=ring&&state!=1;++dx)for(int dy=-ring;dy<=ring&&state!=1;++dy){
                if(std::max(std::abs(dx),std::abs(dy))!=ring)continue;
                auto found=cells.find(Key{cell[0]+dx,cell[1]+dy});if(found==cells.end())continue;
                for(auto j:found->second){
                    const double x=seeds[2*i]-xy[2*j],y=seeds[2*i+1]-xy[2*j+1];const double distance=x*x+y*y;
                    if(distance<limit-tolerance){state=1;break;}
                    if(distance<=limit+tolerance)state=-1;
                }
            }
        }
        PyObject* value=PyLong_FromLong(state);
        if(!value){Py_DECREF(result);PyBuffer_Release(&a);PyBuffer_Release(&b);return nullptr;}
        PyList_SET_ITEM(result,i,value);
    }
    PyBuffer_Release(&a);PyBuffer_Release(&b);return result;
}
static PyMethodDef methods[]={{"membership",membership,METH_VARARGS,"원본 반경 seed 포함 및 경계 재검사 표시"},{nullptr,nullptr,0,nullptr}};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_ground_native",nullptr,-1,methods};
PyMODINIT_FUNC PyInit__ground_native(){return PyModule_Create(&module);}
