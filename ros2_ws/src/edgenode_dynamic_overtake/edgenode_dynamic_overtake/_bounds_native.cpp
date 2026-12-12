#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <array>
#include <vector>
#include <cmath>
#include <limits>

// All support points and directions survive; only scalar execution changes.
using Point = std::array<double,2>;
static bool read_points(PyObject* obj, Py_buffer& view, std::vector<Point>& out) {
    if (PyObject_GetBuffer(obj,&view,PyBUF_CONTIG_RO|PyBUF_FORMAT)<0) return false;
    if (view.itemsize!=8 || view.len%16 || !view.format || view.format[0]!='d') {
        PyBuffer_Release(&view);PyErr_SetString(PyExc_ValueError,"finite contiguous float64 Nx2 required");return false;
    }
    const auto* p=static_cast<const double*>(view.buf);
    for (Py_ssize_t i=0;i<view.len/16;++i) {
        if (!std::isfinite(p[2*i]) || !std::isfinite(p[2*i+1])) {
            PyBuffer_Release(&view);PyErr_SetString(PyExc_ValueError,"finite points required");return false;
        }
        out.push_back({p[2*i],p[2*i+1]});
    }
    if (out.empty()) {PyBuffer_Release(&view);PyErr_SetString(PyExc_ValueError,"nonempty points required");return false;}
    return true;
}

static PyObject* ranges(PyObject*,PyObject* args) {
    PyObject *obj,*axis_obj;
    if (!PyArg_ParseTuple(args,"OO",&obj,&axis_obj)) return nullptr;
    Py_buffer points_view,axes_view;std::vector<Point> points,axes;
    if (!read_points(obj,points_view,points)) return nullptr;
    if (!read_points(axis_obj,axes_view,axes)) {PyBuffer_Release(&points_view);return nullptr;}
    if (axes.size()%2) {
        PyBuffer_Release(&points_view);PyBuffer_Release(&axes_view);
        PyErr_SetString(PyExc_ValueError,"2x2 rotation matrices required");return nullptr;
    }
    std::vector<std::array<double,4>> result;
    Py_BEGIN_ALLOW_THREADS
    for (size_t i=0;i<axes.size();i+=2) {
        double lo0=std::numeric_limits<double>::infinity(),lo1=lo0,hi0=-lo0,hi1=-lo0;
        for (const auto& p:points) {
            const double a=p[0]*axes[i][0]+p[1]*axes[i+1][0];
            const double b=p[0]*axes[i][1]+p[1]*axes[i+1][1];
            lo0=std::min(lo0,a);lo1=std::min(lo1,b);hi0=std::max(hi0,a);hi1=std::max(hi1,b);
        }
        result.push_back({lo0,lo1,hi0,hi1});
    }
    Py_END_ALLOW_THREADS
    PyBuffer_Release(&points_view);PyBuffer_Release(&axes_view);
    PyObject* rows=PyList_New(result.size());if (!rows) return nullptr;
    for (size_t i=0;i<result.size();++i) {
        auto r=result[i];PyObject* row=Py_BuildValue("dddd",r[0],r[1],r[2],r[3]);
        if (!row) {Py_DECREF(rows);return nullptr;}PyList_SET_ITEM(rows,i,row);
    }
    return rows;
}

static double dot(const Point& p,const Point& q) {return p[0]*q[0]+p[1]*q[1];}
static PyObject* clip(PyObject*,PyObject* args) {
    PyObject *obj,*corners;double minimum;
    if (!PyArg_ParseTuple(args,"OOd",&obj,&corners,&minimum)) return nullptr;
    if (!std::isfinite(minimum)||minimum<=0.) {PyErr_SetString(PyExc_ValueError,"positive extent required");return nullptr;}
    Py_buffer points_view,corners_view;std::vector<Point> points,polygon;
    if (!read_points(obj,points_view,points)) return nullptr;
    if (!read_points(corners,corners_view,polygon)) {PyBuffer_Release(&points_view);return nullptr;}
    PyBuffer_Release(&points_view);PyBuffer_Release(&corners_view);
    if (polygon.size()!=4) {PyErr_SetString(PyExc_ValueError,"four containing corners required");return nullptr;}
    Point axis={polygon[1][0]-polygon[0][0],polygon[1][1]-polygon[0][1]};
    double norm=std::sqrt(dot(axis,axis));
    if (!(norm>0.)||!std::isfinite(norm)) {PyErr_SetString(PyExc_ValueError,"nondegenerate box required");return nullptr;}
    axis={axis[0]/norm,axis[1]/norm};const Point normal={-axis[1],axis[0]};
    bool valid=true;
    Py_BEGIN_ALLOW_THREADS
    for (const auto& sign:std::array<Point,4>{{{1.,1.},{1.,-1.},{-1.,1.},{-1.,-1.}}}) {
        Point direction={sign[0]*axis[0]+sign[1]*normal[0],sign[0]*axis[1]+sign[1]*normal[1]};
        double limit=-std::numeric_limits<double>::infinity();
        for (const auto& p:points) limit=std::max(limit,dot(p,direction));
        limit+=minimum+1e-9;std::vector<Point> output;
        for (size_t i=0;i<polygon.size();++i) {
            const auto& p=polygon[i];const auto& q=polygon[(i+1)%polygon.size()];
            double u=dot(p,direction)-limit,v=dot(q,direction)-limit;
            if (u<=0.) output.push_back(p);
            if ((u<0.&&v>0.)||(v<0.&&u>0.)) {
                const double ratio=u/(u-v);
                output.push_back({p[0]+ratio*(q[0]-p[0]),p[1]+ratio*(q[1]-p[1])});
            }
        }
        polygon=std::move(output);
    }
    while (!polygon.empty()&&polygon.size()<8) {
        size_t best=0;double length=-1.;
        for (size_t i=0;i<polygon.size();++i) {
            const auto& p=polygon[i];const auto& q=polygon[(i+1)%polygon.size()];
            Point delta={p[0]-q[0],p[1]-q[1]};double d=std::sqrt(dot(delta,delta));
            if (d>length) {best=i;length=d;}
        }
        const auto p=polygon[best],q=polygon[(best+1)%polygon.size()];
        polygon.insert(polygon.begin()+best+1,{(p[0]+q[0])/2.,(p[1]+q[1])/2.});
    }
    valid=polygon.size()==8;
    for (const auto& p:polygon) valid=valid&&std::isfinite(p[0])&&std::isfinite(p[1]);
    Py_END_ALLOW_THREADS
    if (!valid) {PyErr_SetString(PyExc_ValueError,"clipped footprint requires eight finite support vertices");return nullptr;}
    PyObject* out=PyTuple_New(polygon.size());if (!out) return nullptr;
    for (size_t i=0;i<polygon.size();++i) {
        PyObject* p=Py_BuildValue("dd",polygon[i][0],polygon[i][1]);
        if (!p) {Py_DECREF(out);return nullptr;}PyTuple_SET_ITEM(out,i,p);
    }
    return out;
}
static PyMethodDef methods[]={{"ranges",ranges,METH_VARARGS,"Extrema of every original return in every original direction."},{"clip",clip,METH_VARARGS,"Original four padded support-plane clipping and eight-vertex format."},{nullptr,nullptr,0,nullptr}};
static struct PyModuleDef module={PyModuleDef_HEAD_INIT,"_bounds_native",nullptr,-1,methods};
PyMODINIT_FUNC PyInit__bounds_native(){return PyModule_Create(&module);}
