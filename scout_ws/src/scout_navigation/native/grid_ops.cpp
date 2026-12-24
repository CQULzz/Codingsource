// Optional CPython helpers for exact Scout grid operations. No ROS or NumPy ABI.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <array>
#include <cstring>
#include <map>
#include <memory>
#include <tuple>
#include <vector>

namespace {
using Coord = long long;
constexpr int tile = 128, radius = 16, side = 24, width = tile + 2*radius;
constexpr int blocks = 1 + (tile + side - 2)/side;
constexpr Coord limit = 1LL << 40;

struct Buffer {
    Py_buffer b{};
    ~Buffer() { if (b.obj) PyBuffer_Release(&b); }
};

struct Decref {
    void operator()(PyObject* p) const { Py_DECREF(p); }
};
using Owned = std::unique_ptr<PyObject, Decref>;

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
    // Each world coordinate is identical for every direction and for a
    // whole row/column. Reuse only the immutable integer objects in this call.
    std::array<Owned, 241> xs, ys;
    std::array<Owned, 8> dirs;
    for (int i=0; i<241; ++i) {
        xs[i].reset(PyLong_FromLongLong(x-i));
        ys[i].reset(PyLong_FromLongLong(y-i));
        if (!xs[i] || !ys[i]) return nullptr;
    }
    for (int k=0; k<8; ++k) {
        dirs[k].reset(PyLong_FromLong(k));
        if (!dirs[k]) return nullptr;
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
            Owned key(PyTuple_Pack(3, xs[i].get(), ys[j].get(), dirs[k].get()));
            if (!key) return nullptr;
            PyObject* previous = PyDict_GetItemWithError(low, key.get());
            if (previous) {
                const double old = PyFloat_AsDouble(previous);
                if (PyErr_Occurred()) return nullptr;
                // Ties at zero must retain min(new, old)'s first sign.
                if (old < value || (old == value && value != 0.f && PyFloat_CheckExact(previous)))
                    continue;
            } else if (PyErr_Occurred()) return nullptr;
            Owned number(PyFloat_FromDouble(value));
            if (!number || PyDict_SetItem(low, key.get(), number.get()) < 0) return nullptr;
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
// each heading. Stop templates have no directional readers. Translations
// and turns require separate evaluation on the current layer.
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

// One probe owns buffer exports only until it returns, and only for the
// score tiles reached by this centre's actual gate readers. No NumPy ABI.
struct ScoreView {
    Buffer mask, scores;

    bool load(PyObject* pair) {
        if (mask.b.obj) return true;
        if (!PyTuple_CheckExact(pair) || PyTuple_GET_SIZE(pair) != 2) {
            PyErr_SetString(PyExc_ValueError, "expected a validity and score pair");
            return false;
        }
        constexpr int flags = PyBUF_C_CONTIGUOUS | PyBUF_FORMAT;
        if (PyObject_GetBuffer(PyTuple_GET_ITEM(pair, 0), &mask.b, flags) < 0 ||
            PyObject_GetBuffer(PyTuple_GET_ITEM(pair, 1), &scores.b, flags) < 0) return false;
        const auto& a = mask.b;
        const auto& b = scores.b;
        if (a.ndim != 2 || a.shape[0] != tile || a.shape[1] != tile ||
            a.itemsize != 1 || a.len != tile*tile || !a.format || std::strcmp(a.format,"?") ||
            b.ndim != 3 || b.shape[0] != tile || b.shape[1] != tile || b.shape[2] != 8 ||
            b.itemsize != 4 || b.len != tile*tile*8*4 || !b.format || std::strcmp(b.format,"f")) {
            PyErr_SetString(PyExc_ValueError, "expected native 128-cell Boolean and HT8 FP32 tiles");
            return false;
        }
        return true;
    }
};

struct Probe {
    const unsigned char *support, *veto;
    Coord x, y;
    int col, row;
    PyObject *tiles, *low, *prior;
    ScoreView views[9]{};

    // The two required prior cells are the actual reader and vehicle centre.
    int in_prior(Coord gx, Coord gy) const {
        if (!PySet_GET_SIZE(prior)) return 0;
        Owned key(Py_BuildValue("(LL)", gx, gy));
        return key ? PySet_Contains(prior, key.get()) : -1;
    }

    PyObject* check(PyObject* code) {
        if (!PyBytes_CheckExact(code) || PyBytes_GET_SIZE(code) < 1) return invalid();
        const auto* p = reinterpret_cast<const unsigned char*>(PyBytes_AS_STRING(code));
        const auto* end = p + PyBytes_GET_SIZE(code);
        const int spans = *p++;
        if (!spans || end-p < 3*spans+6 || (end-p-3*spans)%6) return invalid();
        for (int i=0; i<spans; ++i) {
            const int dy = *p++ - halo, a = *p++ - halo, b = *p++ - halo;
            if (dy > halo || a > b || b > halo) return invalid();
            const int start = (row+halo+dy)*padded + col+halo;
            const auto* gap = static_cast<const unsigned char*>(
                std::memchr(support+start+a, 0, b-a+1));
            if (gap) {
                const auto index = gap-support;
                return Py_BuildValue("(s(LL)d)", veto[index] ? "obstacle" : "unknown",
                                     x+(index-start), y+dy, -1.);
            }
        }
        double margin = 1.;
        while (p < end) {
            const int dx = *p++ - halo, dy = *p++ - halo;
            const int k = *p++, z = *p++;
            const int ox = *p++ - halo, oy = *p++ - halo;
            if (dx > halo || dy > halo || k > 7 || (z != 50 && z != 65) ||
                    ox > halo || oy > halo) return invalid();
            const Coord gx = x+dx, gy = y+dy;
            const double threshold = z/100.;
            if (PyDict_GET_SIZE(low)) {
                Owned key(Py_BuildValue("(LLi)", gx, gy, k));
                if (!key) return nullptr;
                PyObject* value = PyDict_GetItemWithError(low, key.get());
                if (value) {
                    const double score = PyFloat_AsDouble(value);
                    if (PyErr_Occurred()) return nullptr;
                    if (score < threshold)
                        return Py_BuildValue("(s(LLiOi)d)", "latched_low", gx, gy, k, value, z, -1.);
                } else if (PyErr_Occurred()) return nullptr;
            }
            const int u = col+dx+tile, v = row+dy+tile;
            const int slot = (v/tile)*3 + u/tile, at = (v%tile)*tile + u%tile;
            PyObject* pair = PyTuple_GET_ITEM(tiles, slot);
            auto& view = views[slot];
            if (pair != Py_None && !view.load(pair)) return nullptr;
            if (pair == Py_None || !static_cast<const unsigned char*>(view.mask.b.buf)[at]) {
                int available = in_prior(gx, gy);
                if (available == 1) available = in_prior(gx-ox, gy-oy);
                if (available < 0) return nullptr;
                if (!available) return Py_BuildValue("(s(LLi)d)", "no_score", gx, gy, k, -1.);
                margin = 0.;
            } else {
                float score;
                std::memcpy(&score, static_cast<const char*>(view.scores.b.buf)+(8*at+k)*4, 4);
                if (score < threshold)
                    return Py_BuildValue("(s(LLidi)d)", "direction", gx, gy, k, double(score), z, -1.);
                margin = std::min(margin, score-threshold);
            }
        }
        return Py_BuildValue("(sOd)", "ok", Py_None, margin);
    }

    static PyObject* invalid() {
        PyErr_SetString(PyExc_ValueError, "malformed motion spans or gate readers");
        return nullptr;
    }
};

// Preserve Layer.check's short-circuit order and its cache. Existing entries
// on this version (including ingress) take precedence over new probes.
PyObject* usable_heads(PyObject*, PyObject* args) {
    Buffer support, veto;
    Coord x, y;
    PyObject *tiles, *low, *prior, *cache, *failures, *options;
    if (!PyArg_ParseTuple(args, "y*y*LLOOOOOO:usable_heads", &support.b, &veto.b,
                          &x, &y, &tiles, &low, &prior, &cache, &failures, &options)) return nullptr;
    if (!valid_planes(support, veto, x, y) ||
        !PyTuple_CheckExact(tiles) || PyTuple_GET_SIZE(tiles) != 9 ||
        !PyDict_CheckExact(low) || !PyFrozenSet_CheckExact(prior) || !PyDict_CheckExact(cache) ||
        !PyTuple_CheckExact(failures) || !PyTuple_CheckExact(options) ||
        PyTuple_GET_SIZE(failures) != PyTuple_GET_SIZE(options) ||
        PyTuple_GET_SIZE(options) > 16) return Probe::invalid();
    Probe probe{static_cast<const unsigned char*>(support.b.buf),
                static_cast<const unsigned char*>(veto.b.buf), x, y,
                int((x%tile+tile)%tile), int((y%tile+tile)%tile), tiles, low, prior};
    Owned heads(PyList_New(0));
    Owned good(Py_BuildValue("(sOd)", "ok", Py_None, 1.));
    if (!heads || !good) return nullptr;
    for (Py_ssize_t i=0; i<PyTuple_GET_SIZE(options); ++i) {
        PyObject* option = PyTuple_GET_ITEM(options, i);
        if (!PyTuple_CheckExact(option) || PyTuple_GET_SIZE(option) != 2) return Probe::invalid();
        PyObject* h = PyTuple_GET_ITEM(option, 0);
        PyObject* moves = PyTuple_GET_ITEM(option, 1);
        if (!PyLong_CheckExact(h) || !PyTuple_CheckExact(moves)) return Probe::invalid();
        Owned stop(Py_BuildValue("(LLOs)", x, y, h, "S"));
        PyObject* failure = PyTuple_GET_ITEM(failures, i);
        if (!stop) return nullptr;
        PyObject* status = PyDict_SetDefault(cache, stop.get(), failure == Py_None ? good.get() : failure);
        if (!status) return nullptr;
        if (!PyTuple_CheckExact(status) || PyTuple_GET_SIZE(status) != 3 ||
            !PyUnicode_Check(PyTuple_GET_ITEM(status, 0))) return Probe::invalid();
        if (PyUnicode_CompareWithASCIIString(PyTuple_GET_ITEM(status, 0), "ok") != 0) continue;
        for (Py_ssize_t j=0; j<PyTuple_GET_SIZE(moves); ++j) {
            PyObject* move = PyTuple_GET_ITEM(moves, j);
            if (!PyTuple_CheckExact(move) || PyTuple_GET_SIZE(move) != 2 ||
                !PyUnicode_CheckExact(PyTuple_GET_ITEM(move, 0))) return Probe::invalid();
            Owned key(Py_BuildValue("(LLOO)", x, y, h, PyTuple_GET_ITEM(move, 0)));
            if (!key) return nullptr;
            PyObject* result = PyDict_GetItemWithError(cache, key.get());
            if (!result) {
                if (PyErr_Occurred()) return nullptr;
                Owned value(probe.check(PyTuple_GET_ITEM(move, 1)));
                if (!value || PyDict_SetItem(cache, key.get(), value.get()) < 0) return nullptr;
                result = value.get(); // held by cache
            }
            if (!PyTuple_CheckExact(result) || PyTuple_GET_SIZE(result) != 3 ||
                !PyUnicode_Check(PyTuple_GET_ITEM(result, 0))) return Probe::invalid();
            if (PyUnicode_CompareWithASCIIString(PyTuple_GET_ITEM(result, 0), "ok") == 0) {
                if (PyList_Append(heads.get(), h) < 0) return nullptr;
                break;
            }
        }
    }
    return PyList_AsTuple(heads.get());
}

// Flanked runs may extend across tiles. Sort by both endpoints and then
// merge adjacent rows globally, exactly as _passages does in Python.
struct PassageTile {
    Buffer direct;
    Owned denied;
};
using Runs = std::vector<std::tuple<Coord, Coord, Coord>>;

PyObject* passages(PyObject*, PyObject* args) try {
    PyObject *entries, *cache, *group, *heads;
    int vertical, radius_cells;
    if (!PyArg_ParseTuple(args, "OpiOOO:passages", &entries, &vertical, &radius_cells,
                          &group, &cache, &heads)) return nullptr;
    if (!PyTuple_CheckExact(entries) || !PyDict_CheckExact(cache) ||
        !PyTuple_CheckExact(group) || PyTuple_GET_SIZE(group) != 2 ||
        radius_cells < 1 || 2LL*radius_cells > halo || !PyCallable_Check(heads)) {
        PyErr_SetString(PyExc_ValueError, "invalid passage options");
        return nullptr;
    }
    Runs runs;
    std::map<std::pair<Coord, Coord>, PassageTile> tiles;
    for (Py_ssize_t i=0; i<PyTuple_GET_SIZE(entries); ++i) {
        PyObject *entry = PyTuple_GET_ITEM(entries, i), *rows, *direct, *denied;
        Coord tx, ty;
        if (!PyTuple_CheckExact(entry) ||
            !PyArg_ParseTuple(entry, "(LL)OOO", &tx, &ty, &rows, &direct, &denied) ||
            !PyList_CheckExact(rows) || !PyDict_CheckExact(denied)) {
            if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, "invalid passage tile");
            return nullptr;
        }
        auto& t = tiles[{tx, ty}];
        if (t.denied) {
            PyErr_SetString(PyExc_ValueError, "duplicate passage tile");
            return nullptr;
        }
        t.denied.reset(Py_NewRef(denied));
        if (PyObject_GetBuffer(direct, &t.direct.b, PyBUF_SIMPLE) < 0) return nullptr;
        if (t.direct.b.len != padded*padded) {
            PyErr_SetString(PyExc_ValueError, "expected a padded direct plane");
            return nullptr;
        }
        for (Py_ssize_t j=0; j<PyList_GET_SIZE(rows); ++j) {
            PyObject* row = PyList_GET_ITEM(rows, j);
            Coord u, a, b;
            if (!PyTuple_CheckExact(row) || !PyArg_ParseTuple(row, "LLL", &u, &a, &b) ||
                u < -limit || u > limit || a < -limit || b > limit || a > b || b-a >= halo) {
                if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, "invalid passage run");
                return nullptr;
            }
            runs.emplace_back(a, b, u);
        }
    }
    std::sort(runs.begin(), runs.end());
    Owned result(PyList_New(0));
    if (!result) return nullptr;
    for (size_t i=0; i<runs.size();) {
        const auto [a, b, lo] = runs[i++];
        Coord hi = lo;
        while (i < runs.size() && runs[i] == std::make_tuple(a, b, hi+1)) {
            ++hi;
            ++i;
        }
        // Midpoint uses Python floor division, including negative odd sums.
        const Coord mid = a+(b-a)/2;
        for (const Coord u : {lo+(hi-lo)/2, lo-radius_cells-1, hi+radius_cells+1}) {
            const Coord x = vertical ? mid : u, y = vertical ? u : mid;
            const Coord tx = x/tile-(x%tile < 0), ty = y/tile-(y%tile < 0);
            const auto found = tiles.find({tx, ty});
            if (found == tiles.end()) continue;
            const auto& t = found->second;
            const int k = int((y-ty*tile+halo)*padded+x-tx*tile+halo);
            if (!static_cast<const unsigned char*>(t.direct.b.buf)[k]) continue;
            Owned xy(Py_BuildValue("(LL)", x, y));
            if (!xy) return nullptr;
            Owned key(PyTuple_Pack(2, xy.get(), group));
            if (!key) return nullptr;
            PyObject* old = PyDict_GetItemWithError(t.denied.get(), key.get());
            if (old) {
                // Only all-heading stop failures can be present here.
                if (PyDict_Update(cache, old) < 0) return nullptr;
                continue;
            }
            if (PyErr_Occurred()) return nullptr;
            // All uncertain stops and all motions use the same current-layer
            // function as regular sites, at the original insertion position.
            Owned hs(PyObject_CallFunctionObjArgs(heads, xy.get(), group, nullptr));
            if (!hs) return nullptr;
            int active = PyObject_IsTrue(hs.get());
            if (active < 0) return nullptr;
            if (!active) continue;
            Owned item(Py_BuildValue("(OOL)", xy.get(), hs.get(), (b-a)/2));
            if (!item || PyList_Append(result.get(), item.get()) < 0) return nullptr;
        }
    }
    return result.release();
} catch (const std::bad_alloc&) {
    return PyErr_NoMemory();
}

struct EvidenceTile {
    Buffer direct, hard, veto;
    static bool mask(Buffer& buf, PyObject* plane) {
        if (PyObject_GetBuffer(plane, &buf.b, PyBUF_C_CONTIGUOUS | PyBUF_FORMAT) < 0)
            return false;
        const auto& a = buf.b;
        if (a.ndim != 2 || a.shape[0] != tile || a.shape[1] != tile ||
            a.itemsize != 1 || a.len != tile*tile || !a.format || std::strcmp(a.format, "?")) {
            PyErr_SetString(PyExc_ValueError, "expected a 128-cell Boolean plane");
            return false;
        }
        return true;
    }
    static bool at(const Buffer& buf, int index) {
        return static_cast<const unsigned char*>(buf.b.buf)[index] != 0;
    }
};

// Visit every unique cell in the completed sweep. Read current direct, hard
// and veto planes in one lookup. Missing tiles never imply direct support.
PyObject* support_counts(PyObject*, PyObject* args) try {
    PyObject *entries, *cells, *prior, *expired;
    if (!PyArg_ParseTuple(args, "OOOO:support_counts", &entries, &cells, &prior, &expired))
        return nullptr;
    if (!PyTuple_CheckExact(entries) || !PySet_CheckExact(cells) ||
        !PyFrozenSet_CheckExact(prior) || !PySet_CheckExact(expired)) {
        PyErr_SetString(PyExc_ValueError, "invalid support count inputs");
        return nullptr;
    }
    std::map<std::pair<Coord, Coord>, EvidenceTile> tiles;
    for (Py_ssize_t i=0; i<PyTuple_GET_SIZE(entries); ++i) {
        PyObject *entry = PyTuple_GET_ITEM(entries, i), *direct, *hard, *veto;
        Coord tx, ty;
        if (!PyTuple_CheckExact(entry) ||
            !PyArg_ParseTuple(entry, "(LL)OOO", &tx, &ty, &direct, &hard, &veto)) {
            if (!PyErr_Occurred()) PyErr_SetString(PyExc_ValueError, "invalid support tile");
            return nullptr;
        }
        auto& t = tiles[{tx, ty}];
        if (t.direct.b.obj) {
            PyErr_SetString(PyExc_ValueError, "duplicate support tile");
            return nullptr;
        }
        if (!t.mask(t.direct, direct) || !t.mask(t.hard, hard) || !t.mask(t.veto, veto))
            return nullptr;
    }
    Py_ssize_t measured = 0, assumed = 0, hard = 0, aged = 0;
    Owned points(PyObject_GetIter(cells));
    if (!points) return nullptr;
    while (PyObject* raw = PyIter_Next(points.get())) {
        Owned point(raw);
        // A non-standard point must take the original Python path, without
        // coercing its coordinates or interpreting another indexing scheme.
        if (!PyTuple_CheckExact(raw) || PyTuple_GET_SIZE(raw) != 2 ||
            !PyLong_CheckExact(PyTuple_GET_ITEM(raw, 0)) ||
            !PyLong_CheckExact(PyTuple_GET_ITEM(raw, 1))) Py_RETURN_NONE;
        int over_x, over_y;
        const Coord x = PyLong_AsLongLongAndOverflow(PyTuple_GET_ITEM(raw, 0), &over_x);
        const Coord y = PyLong_AsLongLongAndOverflow(PyTuple_GET_ITEM(raw, 1), &over_y);
        if (over_x || over_y) Py_RETURN_NONE;
        const Coord tx = x/tile-(x%tile < 0), ty = y/tile-(y%tile < 0);
        const auto found = tiles.find({tx, ty});
        if (found != tiles.end()) {
            const auto& t = found->second;
            const int k = int((y-ty*tile)*tile + (x-tx*tile));
            hard += t.at(t.hard, k);
            if (t.at(t.direct, k)) {
                ++measured;
                continue;
            }
            if (t.at(t.veto, k)) continue;
        }
        const int available = PySet_Contains(prior, raw);
        if (available < 0) return nullptr;
        if (available) {
            ++assumed;
            const int stale = PySet_Contains(expired, raw);
            if (stale < 0) return nullptr;
            aged += stale;
        }
    }
    if (PyErr_Occurred()) return nullptr;
    return Py_BuildValue("(nnnn)", measured, assumed, hard, aged);
} catch (const std::bad_alloc&) {
    return PyErr_NoMemory();
}

PyMethodDef methods[] = {
    {"support_counts", support_counts, METH_VARARGS, "Count current evidence over the entire sweep."},
    {"passages", passages, METH_VARARGS, "Group whole throats and check all measured approach centres."},
    {"usable_heads", usable_heads, METH_VARARGS, "Evaluate each candidate's first available motion on this layer."},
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
