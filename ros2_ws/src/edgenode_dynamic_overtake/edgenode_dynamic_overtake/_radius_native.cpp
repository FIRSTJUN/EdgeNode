#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <map>
#include <vector>

// Exact connectivity of the 3D closed-radius graph, storing only a forest.
// A cell diagonal is sqrt(3)*r/2 < r, so all members are truly connected.
// A single real radius edge joins two connected cells. Already connected
// cell pairs need no more edges; no point, component or extent is discarded.
static PyObject* radius_forest(PyObject*, PyObject* args) {
    PyObject* object;double radius;
    if(!PyArg_ParseTuple(args,"Od",&object,&radius)) return nullptr;
    if(!std::isfinite(radius)||radius<=0){PyErr_SetString(PyExc_ValueError,"positive finite radius required");return nullptr;}
    Py_buffer buffer;
    if(PyObject_GetBuffer(object,&buffer,PyBUF_CONTIG_RO|PyBUF_FORMAT)<0)return nullptr;
    if(buffer.itemsize!=8||buffer.len%24||!buffer.format||buffer.format[0]!='d'){
        PyBuffer_Release(&buffer);PyErr_SetString(PyExc_ValueError,"contiguous float64 Nx3 required");return nullptr;
    }
    const auto* xyz=static_cast<const double*>(buffer.buf);const auto n=buffer.len/24;
    using Key=std::array<int64_t,3>;std::map<Key,std::vector<Py_ssize_t>> cells;
    const double size=radius/2,limit=radius*radius;
    for(Py_ssize_t i=0;i<n;++i){
        Key key;
        for(int k=0;k<3;++k){double value=std::floor(xyz[3*i+k]/size);
            if(!std::isfinite(value)||std::abs(value)>1e12){PyBuffer_Release(&buffer);PyErr_SetString(PyExc_ValueError,"finite bounded points required");return nullptr;}
            key[k]=static_cast<int64_t>(value);
        }
        cells[key].push_back(i);
    }
    std::vector<Py_ssize_t> parent(n);std::iota(parent.begin(),parent.end(),0);
    auto root=[&](Py_ssize_t i){while(parent[i]!=i){parent[i]=parent[parent[i]];i=parent[i];}return i;};
    std::vector<std::array<Py_ssize_t,2>> edges;
    auto join=[&](Py_ssize_t a,Py_ssize_t b){auto x=root(a),y=root(b);if(x!=y){parent[y]=x;edges.push_back({a,b});}};
    for(auto& entry:cells){const auto& points=entry.second;for(auto i:points)join(points.front(),i);}
    for(auto& entry:cells){const auto& key=entry.first;const auto& first=entry.second;
        for(int dx=-2;dx<=2;++dx)for(int dy=-2;dy<=2;++dy)for(int dz=-2;dz<=2;++dz){
            Key other={key[0]+dx,key[1]+dy,key[2]+dz};if(!(key<other))continue;
            auto found=cells.find(other);if(found==cells.end())continue;const auto& second=found->second;
            if(root(first.front())==root(second.front()))continue;
            bool connected=false;
            for(auto a:first){for(auto b:second){
                double x=xyz[3*a]-xyz[3*b],y=xyz[3*a+1]-xyz[3*b+1],z=xyz[3*a+2]-xyz[3*b+2];
                if(x*x+y*y+z*z<=limit){join(a,b);connected=true;break;}
            }if(connected)break;}
        }
    }
    PyBuffer_Release(&buffer);
    PyObject* output=PyList_New(edges.size());if(!output)return nullptr;
    for(size_t i=0;i<edges.size();++i){PyObject* edge=Py_BuildValue("nn",edges[i][0],edges[i][1]);if(!edge){Py_DECREF(output);return nullptr;}PyList_SET_ITEM(output,i,edge);}
    return output;
}
static PyMethodDef methods[]={{"radius_forest",radius_forest,METH_VARARGS,"Exact 3D radius connectivity with linear-size edge storage."},{nullptr,nullptr,0,nullptr}};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_radius_native",nullptr,-1,methods};
PyMODINIT_FUNC PyInit__radius_native(){return PyModule_Create(&module);}
