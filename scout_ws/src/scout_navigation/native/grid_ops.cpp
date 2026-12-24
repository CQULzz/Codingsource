// Optional CPython helpers for exact Scout grid operations. No ROS or NumPy ABI.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <array>
#include <cstring>
#include <tuple>

namespace {
using Coord = long long;
constexpr int tile = 128, radius = 16, side = 24, width = tile + 2*radius;
constexpr int blocks = 1 + (tile + side - 2)/side;
constexpr Coord limit = 1LL << 40;

struct Buffer {
    Py_buffer b{};
    ~Buffer() { if (b.obj) PyBuffer_Release(&b); }
};

// C++ truncates negative division. Match Python's floor division at seams.
Coord block(Coord x) {
    x += side/2;
    return x/side - (x%side < 0);
}

using Rank = std::tuple<int, int, Coord, Coord>;
struct TopSix {
    std::array<Rank, 6> values;
    int count = 0;

    void add(const Rank& value) {
        if (count == 6 && values.back() <= value) return;
        int k = std::min(count, 5);
        while (k > 0 && value < values[k-1]) {
            values[k] = values[k-1];
            --k;
        }
        values[k] = value;
        if (count < 6) ++count;
    }
};

PyObject* rank_tile(PyObject*, PyObject* args) {
    Buffer buf;
    Coord tx, ty;
    if (!PyArg_ParseTuple(args, "y*LL:rank_tile", &buf.b, &tx, &ty)) return nullptr;
    if (buf.b.len != width*width || tx < -limit || tx > limit || ty < -limit || ty > limit) {
        PyErr_SetString(PyExc_ValueError, "expected a 160 by 160 byte apron and bounded tile address");
        return nullptr;
    }
    auto data = static_cast<const unsigned char*>(buf.b.buf);
    std::array<TopSix, blocks*blocks> groups{};
    const Coord left = block(tx*tile), bottom = block(ty*tile);
    for (int row=0; row<tile; ++row) {
        const Coord y = ty*tile + row, j = block(y), dy = y - j*side;
        for (int col=0; col<tile; ++col) {
            const int k = (row+radius)*width + col+radius;
            if (!data[k]) continue;
            int r = 0;
            while (r < radius && data[k-r-1] && data[k+r+1] &&
                   data[k-(r+1)*width] && data[k+(r+1)*width]) ++r;
            if (r < 9) continue;
            const Coord x = tx*tile + col, i = block(x), dx = x - i*side;
            const int slot = (i-left)*blocks + (j-bottom);
            groups[slot].add({-r, static_cast<int>(dx*dx + dy*dy), x, y});
        }
    }
    PyObject* rows = PyList_New(0);
    if (!rows) return nullptr;
    for (int slot=0; slot<blocks*blocks; ++slot) {
        const auto& group = groups[slot];
        for (int k=0; k<group.count; ++k) {
            const auto& [clearance, distance, x, y] = group.values[k];
            PyObject* item = Py_BuildValue("((LL)(iiLL))", left+slot/blocks,
                                           bottom+slot%blocks, clearance, distance, x, y);
            if (!item || PyList_Append(rows, item) < 0) {
                Py_XDECREF(item);
                Py_DECREF(rows);
                return nullptr;
            }
            Py_DECREF(item);
        }
    }
    return rows;
}

PyObject* merge_low(PyObject*, PyObject* args) {
    // Same order as nonzero on [direction, -x, -y]. Preserve the first
    // insertion order and min(new, old), including signed-zero ties.
    PyObject *low, *scores, *scored;
    Coord x, y;
    if (!PyArg_ParseTuple(args, "OLLOO:merge_low", &low, &x, &y, &scores, &scored)) return nullptr;
    Buffer s, ok;
    if (PyObject_GetBuffer(scores, &s.b, PyBUF_STRIDES|PyBUF_FORMAT) < 0 ||
        PyObject_GetBuffer(scored, &ok.b, PyBUF_STRIDES|PyBUF_FORMAT) < 0) return nullptr;
    if (!PyDict_CheckExact(low) || x < -limit || x > limit || y < -limit || y > limit ||
        s.b.ndim != 3 || s.b.shape[0] != 8 || s.b.shape[1] != 241 || s.b.shape[2] != 241 ||
        s.b.itemsize != 4 || !s.b.format || std::strcmp(s.b.format, "f") != 0 ||
        ok.b.ndim != 2 || ok.b.shape[0] != 241 || ok.b.shape[1] != 241 ||
        ok.b.itemsize != 1 || !ok.b.format || std::strcmp(ok.b.format, "?") != 0) {
        PyErr_SetString(PyExc_ValueError, "expected native HT8 float32 scores and a Boolean validity mask");
        return nullptr;
    }
    const auto* data = static_cast<const char*>(s.b.buf);
    const auto* valid = static_cast<const char*>(ok.b.buf);
    for (int k=0; k<8; ++k) for (int i=0; i<241; ++i) {
        const auto* row = data + k*s.b.strides[0] + i*s.b.strides[1];
        const auto* mask = valid + i*ok.b.strides[0];
        for (int j=0; j<241; ++j) {
            if (!mask[j*ok.b.strides[1]]) continue;
            float value;
            std::memcpy(&value, row+j*s.b.strides[2], sizeof(value));
            if (!(value < .65f)) continue;
            PyObject* key = Py_BuildValue("(LLi)", x-i, y-j, k);
            if (!key) return nullptr;
            PyObject* previous = PyDict_GetItemWithError(low, key);
            if (!previous && PyErr_Occurred()) { Py_DECREF(key); return nullptr; }
            const double old = previous ? PyFloat_AsDouble(previous) : 0.;
            if (PyErr_Occurred()) { Py_DECREF(key); return nullptr; }
            if (!previous || !(old < value)) {
                PyObject* number = PyFloat_FromDouble(value);
                if (!number || PyDict_SetItem(low, key, number) < 0) {
                    Py_XDECREF(number);
                    Py_DECREF(key);
                    return nullptr;
                }
                Py_DECREF(number);
            }
            Py_DECREF(key);
        }
    }
    Py_RETURN_NONE;
}

// A run of length < halo, its preceding cell and the first cell after it
// are visible from the tile containing its start. Never clip at a seam.
constexpr int halo = 32, padded = tile + 2*halo;

bool valid_planes(const Buffer& a, const Buffer& b, Coord x, Coord y) {
    return a.b.len == padded*padded && b.b.len == padded*padded &&
           x >= -limit && x <= limit && y >= -limit && y <= limit;
}

PyObject* flanked(PyObject*, PyObject* args) {
    Buffer direct, veto;
    Coord tx, ty;
    int transpose, lo, hi;
    if (!PyArg_ParseTuple(args, "y*y*LLpii:flanked", &direct.b, &veto.b,
                          &tx, &ty, &transpose, &lo, &hi)) return nullptr;
    if (!valid_planes(direct, veto, tx, ty) || lo < 1 || lo >= hi || hi > halo) {
        PyErr_SetString(PyExc_ValueError, "expected two 192 by 192 planes and bounded run widths");
        return nullptr;
    }
    auto measured = static_cast<const unsigned char*>(direct.b.buf);
    auto blocked = static_cast<const unsigned char*>(veto.b.buf);
    PyObject* rows = PyList_New(0);
    if (!rows) return nullptr;
    const int step = transpose ? padded : 1;
    for (int row=0; row<tile; ++row) for (int col=0; col<tile; ++col) {
        const int k = (row+halo)*padded + col+halo;
        if (!measured[k] || measured[k-step] || !blocked[k-step]) continue;
        int n = 1;
        while (n < hi && measured[k+n*step]) ++n;
        if (n < lo || n == hi || !blocked[k+n*step]) continue;
        const Coord x = tx*tile+col, y = ty*tile+row;
        const Coord u = transpose ? x : y, a = transpose ? y : x;
        PyObject* item = Py_BuildValue("(LLL)", u, a, a+n-1);
        if (!item || PyList_Append(rows, item) < 0) {
            Py_XDECREF(item);
            Py_DECREF(rows);
            return nullptr;
        }
        Py_DECREF(item);
    }
    return rows;
}

// Return the first absent cell in the exact order supplied by Python for
// each heading. Stop templates have no directional readers. All translations
// and turns are checked by the regular current-layer code.
PyObject* stop_checks(PyObject*, PyObject* args) {
    Buffer support, veto, encoded;
    Coord x, y;
    if (!PyArg_ParseTuple(args, "y*y*LLy*:stop_checks", &support.b, &veto.b,
                          &x, &y, &encoded.b)) return nullptr;
    if (!valid_planes(support, veto, x, y) || encoded.b.len < 1) {
        PyErr_SetString(PyExc_ValueError, "invalid stop planes, centre or template");
        return nullptr;
    }
    auto ok = static_cast<const unsigned char*>(support.b.buf);
    auto blocked = static_cast<const unsigned char*>(veto.b.buf);
    auto pos = static_cast<const unsigned char*>(encoded.b.buf);
    const auto end = pos + encoded.b.len;
    const int count = *pos++;
    if (count != 2 && count != 16) {
        PyErr_SetString(PyExc_ValueError, "expected two or sixteen headings");
        return nullptr;
    }
    const int row = static_cast<int>((y%tile+tile)%tile) + halo;
    const int col = static_cast<int>((x%tile+tile)%tile) + halo;
    std::array<int, 16> first{};
    PyObject* result = PyTuple_New(count);
    if (!result) return nullptr;
    for (int h=0; h<count; ++h) {
        if (pos == end) goto invalid;
        const int spans = *pos++;
        if (spans == 0 || end-pos < 3*spans) goto invalid;
        int dx=0, dy=0, missing=-1;
        for (int i=0; i<spans; ++i) {
            const int j = *pos++ - halo;
            const int l = *pos++ - halo;
            const int r = *pos++ - halo;
            if (j > halo || l > r || r > halo) goto invalid;
            if (missing >= 0) continue;
            const int start = (row+j)*padded + col;
            for (int t=l; t<=r; ++t) {
                if (!ok[start+t]) {
                    missing=start+t;
                    dx=t;
                    dy=j;
                    break;
                }
            }
        }
        // Opposite headings often fail on the same cell. Share only identical,
        // immutable diagnostics. Every footprint above was checked separately.
        int matching = 0;
        while (matching < h && first[matching] != missing) ++matching;
        first[h] = missing;
        PyObject* item;
        if (missing < 0) item = Py_NewRef(Py_None);
        else if (matching < h) item = Py_NewRef(PyTuple_GET_ITEM(result, matching));
        else item = Py_BuildValue("(s(LL)d)", blocked[missing] ? "obstacle" : "unknown",
                                  x+dx, y+dy, -1.);
        if (!item) { Py_DECREF(result); return nullptr; }
        PyTuple_SET_ITEM(result, h, item);
    }
    if (pos == end) return result;
invalid:
    Py_DECREF(result);
    PyErr_SetString(PyExc_ValueError, "truncated or out-of-bounds stop spans");
    return nullptr;
}

PyMethodDef methods[] = {
    {"flanked", flanked, METH_VARARGS, "Find whole measured runs bounded by two current vetoes."},
    {"stop_checks", stop_checks, METH_VARARGS, "Check the listed heading footprints on current evidence."},
    {"rank_tile", rank_tile, METH_VARARGS, "Rank measured cross clearances within one tile."},
    {"merge_low", merge_low, METH_VARARGS, "Merge a current HT crop into a simulation's low-score history."},
    {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_grid_ops", nullptr, -1, methods,
                      nullptr, nullptr, nullptr, nullptr};
} // namespace

PyMODINIT_FUNC PyInit__grid_ops() { return PyModule_Create(&module); }
