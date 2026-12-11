// AeroLab core: mesh registry, loaders (STL/OBJ/PLY/3MF), procedural samples, stats.
// Coordinate convention for samples: +X aft (cruise airflow direction), +Y up, +Z starboard.
#include "internal.h"
#include "../include/aerocore.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace aero {
namespace {
std::mutex g_mu;
std::map<int, Mesh> g_meshes;
int g_next = 0;
std::string g_error;
} // namespace

void set_error(const std::string& msg) {
    std::lock_guard<std::mutex> lk(g_mu);
    g_error = msg;
}
const std::string& last_error_str() { return g_error; }

Mesh* mesh_get(int h) {
    auto it = g_meshes.find(h);
    return it == g_meshes.end() ? nullptr : &it->second;
}
int mesh_add(Mesh&& m) {
    std::lock_guard<std::mutex> lk(g_mu);
    int h = g_next++;
    g_meshes.emplace(h, std::move(m));
    return h;
}

double mesh_signed_volume(const Mesh& m) {
    double vol = 0;
    for (auto& tr : m.t) {
        const Vec3& a = m.v[tr[0]]; const Vec3& b = m.v[tr[1]]; const Vec3& c = m.v[tr[2]];
        vol += dot(a, cross(b, c)) / 6.0;
    }
    return vol;
}

bool mesh_is_closed(const Mesh& m) {
    if (m.t.empty()) return false;
    std::unordered_map<uint64_t, int> edges;
    edges.reserve(m.t.size() * 3);
    for (auto& tr : m.t)
        for (int e = 0; e < 3; e++) {
            uint32_t a = tr[e], b = tr[(e + 1) % 3];
            uint64_t key = (uint64_t)std::min(a, b) << 32 | std::max(a, b);
            edges[key]++;
        }
    for (auto& kv : edges) if (kv.second != 2) return false;
    return true;
}

Vec3 mesh_centroid(const Mesh& m) {
    double vol = mesh_signed_volume(m);
    if (std::fabs(vol) > 1e-18 && mesh_is_closed(m)) {
        Vec3 c{};
        for (auto& tr : m.t) {
            const Vec3& a = m.v[tr[0]]; const Vec3& b = m.v[tr[1]]; const Vec3& d = m.v[tr[2]];
            double w = dot(a, cross(b, d)) / 6.0; // signed tetra volume
            c += (a + b + d) * (w * 0.25);
        }
        return c / vol;
    }
    Vec3 c{}; double area = 0;
    for (auto& tr : m.t) {
        const Vec3& a = m.v[tr[0]]; const Vec3& b = m.v[tr[1]]; const Vec3& d = m.v[tr[2]];
        double ar = 0.5 * norm(cross(b - a, d - a));
        c += (a + b + d) * (ar / 3.0);
        area += ar;
    }
    if (area > 0) return c / area;
    if (!m.v.empty()) {
        Vec3 s{}; for (auto& p : m.v) s += p;
        return s / (double)m.v.size();
    }
    return {};
}
} // namespace aero

using namespace aero;

extern "C" const char* aero_version(void) { return "AeroLab core 1.0"; }
extern "C" const char* aero_last_error(void) {
    // Note: returned pointer is invalidated by the next error-setting call.
    static thread_local std::string copy;
    copy = last_error_str();
    return copy.c_str();
}

namespace {

// ---------- small utilities ----------
std::string lower_str(std::string s) {
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

struct Key3 {
    int64_t x, y, z;
    bool operator==(const Key3& o) const { return x == o.x && y == o.y && z == o.z; }
};
struct Key3Hash {
    size_t operator()(const Key3& k) const {
        size_t h = std::hash<int64_t>{}(k.x * 1000003LL ^ k.y);
        h ^= std::hash<int64_t>{}(k.z + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2));
        return h;
    }
};

// Weld coincident vertices (quantized to 1e-7 m) and drop degenerate index triples.
Mesh weld(const std::vector<Vec3>& verts, const std::vector<std::array<uint32_t, 3>>& tris) {
    Mesh m;
    // Weld quantum relative to mesh extent (robust for very small/large scales).
    double extent = 0;
    if (!verts.empty()) {
        Vec3 mn = verts[0], mx = verts[0];
        for (auto& p : verts) {
            mn.x = std::min(mn.x, p.x); mn.y = std::min(mn.y, p.y); mn.z = std::min(mn.z, p.z);
            mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z);
        }
        extent = norm(mx - mn);
    }
    double quantum = std::max(extent * 1e-7, 1e-12);
    double inv_q = 1.0 / quantum;
    std::unordered_map<Key3, uint32_t, Key3Hash> map;
    map.reserve(verts.size() * 2);
    std::vector<uint32_t> remap(verts.size());
    for (size_t i = 0; i < verts.size(); i++) {
        Key3 k{(int64_t)std::llround(verts[i].x * inv_q), (int64_t)std::llround(verts[i].y * inv_q),
               (int64_t)std::llround(verts[i].z * inv_q)};
        auto it = map.find(k);
        if (it == map.end()) {
            uint32_t id = (uint32_t)m.v.size();
            map.emplace(k, id);
            m.v.push_back(verts[i]);
            remap[i] = id;
        } else remap[i] = it->second;
    }
    for (auto& tr : tris) {
        std::array<uint32_t, 3> t{remap[tr[0]], remap[tr[1]], remap[tr[2]]};
        if (t[0] != t[1] && t[1] != t[2] && t[0] != t[2]) m.t.push_back(t);
    }
    return m;
}

Mesh weld_soup(const std::vector<Vec3>& soup) { // soup = 3 verts per triangle
    std::vector<std::array<uint32_t, 3>> tris;
    for (size_t i = 0; i + 2 < soup.size(); i += 3)
        tris.push_back({(uint32_t)i, (uint32_t)i + 1, (uint32_t)i + 2});
    return weld(soup, tris);
}

bool parse_doubles(const char* s, const char* end, std::vector<double>& out) {
    while (s < end) {
        while (s < end && (std::isspace((unsigned char)*s) || *s == ',')) s++;
        if (s >= end) break;
        char* nxt = nullptr;
        double v = std::strtod(s, &nxt);
        if (nxt == s) return false;
        out.push_back(v);
        s = nxt;
    }
    return true;
}

// ---------- STL ----------
bool load_stl(const unsigned char* data, size_t len, Mesh& out) {
    // Binary STL: 80-byte header, uint32 count, 50 bytes/triangle.
    if (len >= 84) {
        uint32_t n;
        std::memcpy(&n, data + 80, 4);
        if (n > 0 && 84 + (size_t)n * 50 == len) {
            std::vector<Vec3> soup;
            soup.reserve((size_t)n * 3);
            const unsigned char* p = data + 84;
            for (uint32_t i = 0; i < n; i++, p += 50) {
                for (int k = 0; k < 3; k++) {
                    float f[3];
                    std::memcpy(f, p + 12 + k * 12, 12);
                    soup.push_back({f[0], f[1], f[2]});
                }
            }
            out = weld_soup(soup);
            return !out.t.empty();
        }
    }
    // ASCII STL.
    std::string text((const char*)data, len);
    std::vector<Vec3> soup;
    size_t pos = 0;
    while (true) {
        size_t vpos = text.find("vertex", pos);
        if (vpos == std::string::npos) break;
        const char* s = text.c_str() + vpos + 6;
        std::vector<double> vals;
        // Parse exactly 3 numbers from this line.
        const char* line_end = std::strchr(s, '\n');
        if (!line_end) line_end = text.c_str() + text.size();
        if (!parse_doubles(s, line_end, vals) || vals.size() < 3) return false;
        soup.push_back({vals[0], vals[1], vals[2]});
        pos = vpos + 6;
    }
    if (soup.size() < 3 || soup.size() % 3 != 0) return false;
    out = weld_soup(soup);
    return !out.t.empty();
}

// ---------- OBJ ----------
bool load_obj(const unsigned char* data, size_t len, Mesh& out) {
    std::string text((const char*)data, len);
    std::vector<Vec3> verts;
    std::vector<std::array<uint32_t, 3>> tris;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t eol = text.find('\n', pos);
        if (eol == std::string::npos) eol = text.size();
        std::string line = text.substr(pos, eol - pos);
        pos = eol + 1;
        if (line.size() >= 2 && line[0] == 'v' && line[1] == ' ') {
            std::vector<double> vals;
            if (parse_doubles(line.c_str() + 2, line.c_str() + line.size(), vals) && vals.size() >= 3)
                verts.push_back({vals[0], vals[1], vals[2]});
        } else if (line.size() >= 2 && line[0] == 'f' && line[1] == ' ') {
            std::vector<uint32_t> idx;
            const char* s = line.c_str() + 2;
            const char* end = line.c_str() + line.size();
            while (s < end) {
                while (s < end && std::isspace((unsigned char)*s)) s++;
                if (s >= end) break;
                char* nxt = nullptr;
                long v = std::strtol(s, &nxt, 10);
                if (nxt == s) break;
                s = nxt;
                while (s < end && !std::isspace((unsigned char)*s)) s++; // skip /vt/vn
                long id = v > 0 ? v - 1 : (long)verts.size() + v;
                if (id < 0 || id >= (long)verts.size()) return false;
                idx.push_back((uint32_t)id);
            }
            for (size_t k = 1; k + 1 < idx.size(); k++)
                tris.push_back({idx[0], idx[k], idx[k + 1]});
        }
    }
    if (verts.empty() || tris.empty()) return false;
    out = weld(verts, tris);
    return !out.t.empty();
}

// ---------- PLY ----------
struct PlyProp { std::string name; std::string type; bool is_list = false; std::string count_type; };
double ply_read_scalar(const unsigned char*& p, const std::string& t) {
    double v = 0;
    if (t == "char" || t == "int8") { int8_t x; std::memcpy(&x, p, 1); v = x; p += 1; }
    else if (t == "uchar" || t == "uint8") { uint8_t x; std::memcpy(&x, p, 1); v = x; p += 1; }
    else if (t == "short" || t == "int16") { int16_t x; std::memcpy(&x, p, 2); v = x; p += 2; }
    else if (t == "ushort" || t == "uint16") { uint16_t x; std::memcpy(&x, p, 2); v = x; p += 2; }
    else if (t == "int" || t == "int32") { int32_t x; std::memcpy(&x, p, 4); v = x; p += 4; }
    else if (t == "uint" || t == "uint32") { uint32_t x; std::memcpy(&x, p, 4); v = x; p += 4; }
    else if (t == "float" || t == "float32") { float x; std::memcpy(&x, p, 4); v = x; p += 4; }
    else if (t == "double" || t == "float64") { double x; std::memcpy(&x, p, 8); v = x; p += 8; }
    return v;
}

bool load_ply(const unsigned char* data, size_t len, Mesh& out) {
    std::string head((const char*)data, std::min(len, (size_t)65536));
    size_t hdr_end = head.find("end_header");
    if (hdr_end == std::string::npos) return false;
    size_t body_off = head.find('\n', hdr_end);
    if (body_off == std::string::npos) return false;
    body_off += 1;
    bool binary = head.find("binary_little_endian") != std::string::npos;
    if (head.find("binary_big_endian") != std::string::npos) return false; // unsupported, documented

    struct Elem { std::string name; long count = 0; std::vector<PlyProp> props; };
    std::vector<Elem> elems;
    size_t pos = 0;
    std::string header = head.substr(0, hdr_end);
    while (pos < header.size()) {
        size_t eol = header.find('\n', pos);
        if (eol == std::string::npos) eol = header.size();
        std::string line = header.substr(pos, eol - pos);
        pos = eol + 1;
        // tokenize
        std::vector<std::string> tok;
        size_t i = 0;
        while (i < line.size()) {
            while (i < line.size() && std::isspace((unsigned char)line[i])) i++;
            size_t j = i;
            while (j < line.size() && !std::isspace((unsigned char)line[j])) j++;
            if (j > i) tok.push_back(line.substr(i, j - i));
            i = j;
        }
        if (tok.size() >= 3 && tok[0] == "element") {
            Elem e; e.name = tok[1]; e.count = std::strtol(tok[2].c_str(), nullptr, 10);
            elems.push_back(e);
        } else if (!elems.empty() && tok.size() >= 3 && tok[0] == "property") {
            PlyProp pr;
            if (tok[1] == "list" && tok.size() >= 5) {
                pr.is_list = true; pr.count_type = tok[2]; pr.type = tok[3]; pr.name = tok[4];
            } else { pr.type = tok[1]; pr.name = tok[2]; }
            elems.back().props.push_back(pr);
        }
    }

    std::vector<Vec3> verts;
    std::vector<std::array<uint32_t, 3>> tris;
    if (binary) {
        const unsigned char* p = data + body_off;
        const unsigned char* end = data + len;
        for (auto& e : elems) {
            for (long i = 0; i < e.count; i++) {
                Vec3 vtx; std::vector<uint32_t> face;
                for (auto& pr : e.props) {
                    if (p >= end) return false;
                    if (pr.is_list) {
                        int cnt = (int)ply_read_scalar(p, pr.count_type);
                        for (int k = 0; k < cnt; k++) {
                            double val = ply_read_scalar(p, pr.type);
                            if (e.name == "face") face.push_back((uint32_t)val);
                        }
                    } else {
                        double val = ply_read_scalar(p, pr.type);
                        if (e.name == "vertex") {
                            if (pr.name == "x") vtx.x = val;
                            else if (pr.name == "y") vtx.y = val;
                            else if (pr.name == "z") vtx.z = val;
                        }
                    }
                }
                if (e.name == "vertex") verts.push_back(vtx);
                else if (e.name == "face")
                    for (size_t k = 1; k + 1 < face.size(); k++) tris.push_back({face[0], face[k], face[k + 1]});
            }
        }
    } else {
        std::string body((const char*)data + body_off, len - body_off);
        const char* s = body.c_str();
        const char* end = s + body.size();
        auto next_num = [&]() -> double {
            while (s < end && std::isspace((unsigned char)*s)) s++;
            char* nxt = nullptr;
            double v = std::strtod(s, &nxt);
            s = (nxt == s) ? end : nxt;
            return v;
        };
        for (auto& e : elems) {
            for (long i = 0; i < e.count; i++) {
                Vec3 vtx; std::vector<uint32_t> face;
                for (auto& pr : e.props) {
                    if (pr.is_list) {
                        int cnt = (int)next_num();
                        for (int k = 0; k < cnt; k++) {
                            double val = next_num();
                            if (e.name == "face") face.push_back((uint32_t)val);
                        }
                    } else {
                        double val = next_num();
                        if (e.name == "vertex") {
                            if (pr.name == "x") vtx.x = val;
                            else if (pr.name == "y") vtx.y = val;
                            else if (pr.name == "z") vtx.z = val;
                        }
                    }
                }
                if (e.name == "vertex") verts.push_back(vtx);
                else if (e.name == "face")
                    for (size_t k = 1; k + 1 < face.size(); k++) tris.push_back({face[0], face[k], face[k + 1]});
            }
        }
    }
    if (verts.empty() || tris.empty()) return false;
    for (auto& tr : tris)
        for (int k = 0; k < 3; k++) if (tr[k] >= verts.size()) return false;
    out = weld(verts, tris);
    return !out.t.empty();
}

// ---------- inflate (RFC 1951), original implementation ----------
struct BitReader {
    const unsigned char* p; const unsigned char* end;
    uint32_t bitbuf = 0; int bitcnt = 0;
    int bits(int n) {
        while (bitcnt < n) {
            if (p >= end) return -1;
            bitbuf |= (uint32_t)(*p++) << bitcnt;
            bitcnt += 8;
        }
        int v = (int)(bitbuf & ((1u << n) - 1u));
        bitbuf >>= n; bitcnt -= n;
        return v;
    }
    void align_byte() { int drop = bitcnt % 8; bitbuf >>= drop; bitcnt -= drop; }
};
struct Huffman {
    // Canonical Huffman decoding via counts + sorted symbols.
    int counts[16] = {0};
    std::vector<int> symbols;
    bool build(const std::vector<int>& lengths) {
        for (int l : lengths) { if (l < 0 || l > 15) return false; counts[l]++; }
        counts[0] = 0;
        int offs[16] = {0};
        for (int i = 1; i < 16; i++) offs[i] = offs[i - 1] + counts[i - 1];
        symbols.assign(lengths.size(), 0);
        int total = 0;
        for (size_t s = 0; s < lengths.size(); s++)
            if (lengths[s]) { symbols[offs[lengths[s]]++] = (int)s; total++; }
        symbols.resize(total);
        return true;
    }
    int decode(BitReader& br) const {
        int code = 0, first = 0, index = 0;
        for (int len = 1; len <= 15; len++) {
            int b = br.bits(1);
            if (b < 0) return -1;
            code |= b;
            int count = counts[len];
            if (code - first < count) return symbols[index + (code - first)];
            index += count;
            first = (first + count) << 1;
            code <<= 1;
        }
        return -1;
    }
};
bool inflate_data(const unsigned char* data, size_t len, std::vector<unsigned char>& out) {
    static const int len_base[29] = {3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258};
    static const int len_extra[29] = {0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0};
    static const int dist_base[30] = {1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577};
    static const int dist_extra[30] = {0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};
    BitReader br{data, data + len};
    while (true) {
        int bfinal = br.bits(1);
        int btype = br.bits(2);
        if (bfinal < 0 || btype < 0) return false;
        if (btype == 0) {
            br.align_byte();
            // Remaining buffered whole bytes belong to the stream; rewind them.
            int buffered = br.bitcnt / 8;
            br.p -= buffered; br.bitbuf = 0; br.bitcnt = 0;
            if (br.end - br.p < 4) return false;
            int slen = br.p[0] | (br.p[1] << 8);
            int nlen = br.p[2] | (br.p[3] << 8);
            br.p += 4;
            if ((slen & 0xffff) != (~nlen & 0xffff)) return false;
            if (br.end - br.p < slen) return false;
            out.insert(out.end(), br.p, br.p + slen);
            br.p += slen;
        } else {
            Huffman lit, dist;
            if (btype == 1) {
                std::vector<int> ll(288), dd(32, 5);
                for (int i = 0; i < 288; i++) ll[i] = i < 144 ? 8 : i < 256 ? 9 : i < 280 ? 7 : 8;
                if (!lit.build(ll) || !dist.build(dd)) return false;
            } else if (btype == 2) {
                int hlit = br.bits(5) + 257;
                int hdist = br.bits(5) + 1;
                int hclen = br.bits(4) + 4;
                if (hlit > 288 || hdist > 32) return false;
                static const int order[19] = {16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15};
                std::vector<int> clen(19, 0);
                for (int i = 0; i < hclen; i++) { int v = br.bits(3); if (v < 0) return false; clen[order[i]] = v; }
                Huffman ch;
                if (!ch.build(clen)) return false;
                std::vector<int> lengths(hlit + hdist, 0);
                for (int i = 0; i < hlit + hdist;) {
                    int sym = ch.decode(br);
                    if (sym < 0) return false;
                    if (sym < 16) lengths[i++] = sym;
                    else if (sym == 16) {
                        if (i == 0) return false;
                        int rep = 3 + br.bits(2); int prev = lengths[i - 1];
                        if (i + rep > hlit + hdist) return false;
                        while (rep--) lengths[i++] = prev;
                    } else if (sym == 17) {
                        int rep = 3 + br.bits(3);
                        if (i + rep > hlit + hdist) return false;
                        while (rep--) lengths[i++] = 0;
                    } else {
                        int rep = 11 + br.bits(7);
                        if (i + rep > hlit + hdist) return false;
                        while (rep--) lengths[i++] = 0;
                    }
                }
                std::vector<int> ll(lengths.begin(), lengths.begin() + hlit);
                std::vector<int> dd(lengths.begin() + hlit, lengths.end());
                if (!lit.build(ll) || !dist.build(dd)) return false;
            } else return false;
            while (true) {
                int sym = lit.decode(br);
                if (sym < 0) return false;
                if (sym < 256) out.push_back((unsigned char)sym);
                else if (sym == 256) break;
                else {
                    int li = sym - 257;
                    if (li >= 29) return false;
                    int length = len_base[li] + (len_extra[li] ? br.bits(len_extra[li]) : 0);
                    int dsym = dist.decode(br);
                    if (dsym < 0 || dsym >= 30) return false;
                    int distance = dist_base[dsym] + (dist_extra[dsym] ? br.bits(dist_extra[dsym]) : 0);
                    if (distance <= 0 || (size_t)distance > out.size()) return false;
                    size_t from = out.size() - distance;
                    for (int k = 0; k < length; k++) out.push_back(out[from + k]);
                }
            }
        }
        if (bfinal) break;
    }
    return true;
}

// ---------- 3MF (zip + XML) ----------
uint16_t rd16(const unsigned char* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
uint32_t rd32(const unsigned char* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

bool xml_attr(const std::string& tag, const char* name, double& val) {
    std::string key = std::string(name) + "=\"";
    size_t p = tag.find(key);
    if (p == std::string::npos) { key = std::string(name) + "='"; p = tag.find(key); }
    if (p == std::string::npos) return false;
    val = std::strtod(tag.c_str() + p + key.size(), nullptr);
    return true;
}

bool load_3mf(const unsigned char* data, size_t len, Mesh& out) {
    // Find End Of Central Directory.
    if (len < 22) return false;
    size_t eocd = SIZE_MAX;
    for (size_t i = len - 22;; i--) {
        if (rd32(data + i) == 0x06054b50u) { eocd = i; break; }
        if (i == 0 || len - i > 65557) break;
    }
    if (eocd == SIZE_MAX) return false;
    int entries = rd16(data + eocd + 10);
    size_t cd = rd32(data + eocd + 16);
    std::string model_xml;
    for (int e = 0; e < entries && cd + 46 <= len; e++) {
        if (rd32(data + cd) != 0x02014b50u) break;
        int method = rd16(data + cd + 10);
        size_t comp_size = rd32(data + cd + 20);
        size_t name_len = rd16(data + cd + 28);
        size_t extra_len = rd16(data + cd + 30);
        size_t comment_len = rd16(data + cd + 32);
        size_t local_off = rd32(data + cd + 42);
        std::string name((const char*)data + cd + 46, name_len);
        cd += 46 + name_len + extra_len + comment_len;
        std::string lname = lower_str(name);
        if (lname.find(".model") == std::string::npos) continue;
        if (local_off + 30 > len || rd32(data + local_off) != 0x04034b50u) continue;
        size_t lname_len = rd16(data + local_off + 26);
        size_t lextra_len = rd16(data + local_off + 28);
        size_t payload = local_off + 30 + lname_len + lextra_len;
        if (payload + comp_size > len) continue;
        std::vector<unsigned char> raw;
        if (method == 0) raw.assign(data + payload, data + payload + comp_size);
        else if (method == 8) { if (!inflate_data(data + payload, comp_size, raw)) continue; }
        else continue;
        model_xml.append((const char*)raw.data(), raw.size());
    }
    if (model_xml.empty()) return false;
    // Unit conversion to meters (3MF default is millimeter).
    double unit_scale = 0.001;
    size_t upos = model_xml.find("unit=");
    if (upos != std::string::npos) {
        std::string u = lower_str(model_xml.substr(upos, 40));
        if (u.find("meter") != std::string::npos && u.find("milli") == std::string::npos &&
            u.find("centi") == std::string::npos) unit_scale = 1.0;
        else if (u.find("centimeter") != std::string::npos) unit_scale = 0.01;
        else if (u.find("inch") != std::string::npos) unit_scale = 0.0254;
        else if (u.find("foot") != std::string::npos) unit_scale = 0.3048;
        else if (u.find("micron") != std::string::npos) unit_scale = 1e-6;
    }
    // Parse all <vertex .../> and <triangle .../> elements. Build-item transforms
    // and component references are not applied (documented limitation).
    std::vector<Vec3> verts;
    std::vector<std::array<uint32_t, 3>> tris;
    size_t pos = 0;
    while (true) {
        size_t vpos = model_xml.find("<vertex", pos);
        size_t tpos = model_xml.find("<triangle", pos);
        if (vpos == std::string::npos && tpos == std::string::npos) break;
        bool is_vertex = tpos == std::string::npos || (vpos != std::string::npos && vpos < tpos);
        size_t start = is_vertex ? vpos : tpos;
        size_t close = model_xml.find('>', start);
        if (close == std::string::npos) break;
        std::string tag = model_xml.substr(start, close - start);
        pos = close + 1;
        if (is_vertex) {
            double x, y, z;
            if (xml_attr(tag, "x", x) && xml_attr(tag, "y", y) && xml_attr(tag, "z", z))
                verts.push_back({x * unit_scale, y * unit_scale, z * unit_scale});
        } else {
            double a, b, c;
            if (xml_attr(tag, "v1", a) && xml_attr(tag, "v2", b) && xml_attr(tag, "v3", c))
                tris.push_back({(uint32_t)a, (uint32_t)b, (uint32_t)c});
        }
    }
    if (verts.empty() || tris.empty()) return false;
    for (auto& tr : tris) for (int k = 0; k < 3; k++) if (tr[k] >= verts.size()) return false;
    out = weld(verts, tris);
    return !out.t.empty();
}

// ---------- procedural samples ----------
double naca0012_half_thickness(double x) { // x in [0,1], closed trailing edge
    if (x < 0) x = 0; if (x > 1) x = 1;
    return 5.0 * 0.12 * (0.2969 * std::sqrt(x) - 0.1260 * x - 0.3516 * x * x +
                         0.2843 * x * x * x - 0.1036 * x * x * x * x);
}
// Section perimeter points (x=chordwise from LE, y=thickness), CCW when viewed
// from +Z with x aft / y up: start at TE, upper surface to LE, lower back to TE.
std::vector<std::pair<double, double>> airfoil_perimeter(int n_side) {
    std::vector<std::pair<double, double>> pts;
    for (int i = n_side; i >= 0; i--) { // upper TE -> LE
        double x = 0.5 * (1.0 - std::cos(kPi * i / n_side)); // cosine clustering; i=n_side -> x=1
        // note: i=n_side gives x=1 (TE), i=0 gives x=0 (LE)
        pts.push_back({x, naca0012_half_thickness(x)});
    }
    for (int i = 1; i < n_side; i++) { // lower LE -> TE (excl. endpoints, TE closes loop)
        double x = 0.5 * (1.0 - std::cos(kPi * i / n_side));
        pts.push_back({x, -naca0012_half_thickness(x)});
    }
    return pts;
}

// Extrude an airfoil section along Z between stations; chord/taper/LE-offset per station.
void add_wing(Mesh& m, double span, double root_chord, double tip_chord, double sweep_offset,
              double y_offset, double x_offset, double z_center, int n_span, int n_side) {
    auto per = airfoil_perimeter(n_side);
    int np = (int)per.size();
    std::vector<std::vector<uint32_t>> rings;
    for (int s = 0; s <= n_span; s++) {
        double f = (double)s / n_span;              // 0..1 across span
        double zrel = (f - 0.5) * span;             // -span/2..span/2
        double taper_f = std::fabs(zrel) / (span * 0.5); // 0 root, 1 tip
        double chord = root_chord + (tip_chord - root_chord) * taper_f;
        double le_x = x_offset + sweep_offset * taper_f;
        std::vector<uint32_t> ring;
        for (auto& pt : per) {
            ring.push_back((uint32_t)m.v.size());
            m.v.push_back({le_x + pt.first * chord, y_offset + pt.second * chord, z_center + zrel});
        }
        rings.push_back(ring);
    }
    for (int s = 0; s < n_span; s++)
        for (int i = 0; i < np; i++) {
            int j = (i + 1) % np;
            uint32_t a = rings[s][i], b = rings[s][j], c = rings[s + 1][j], d = rings[s + 1][i];
            // Perimeter is CCW from +Z; span increases +Z. Outward winding:
            m.t.push_back({a, b, c});
            m.t.push_back({a, c, d});
        }
    // Tip caps as fans around ring centroid.
    for (int end = 0; end < 2; end++) {
        auto& ring = end == 0 ? rings.front() : rings.back();
        Vec3 c{};
        for (uint32_t id : ring) c += m.v[id];
        c = c / (double)ring.size();
        uint32_t cid = (uint32_t)m.v.size();
        m.v.push_back(c);
        for (int i = 0; i < np; i++) {
            int j = (i + 1) % np;
            if (end == 0) m.t.push_back({cid, ring[j], ring[i]});  // normal -Z
            else m.t.push_back({cid, ring[i], ring[j]});           // normal +Z
        }
    }
}

void add_tube(Mesh& m, double x0, double x1, double r0, double r1, double y0, int n_axial, int n_around,
              double bulge) {
    std::vector<std::vector<uint32_t>> rings;
    for (int s = 0; s <= n_axial; s++) {
        double f = (double)s / n_axial;
        double x = x0 + (x1 - x0) * f;
        double r = (r0 + (r1 - r0) * f) * (1.0 + bulge * std::sin(kPi * f));
        if (s == 0 || s == n_axial) r = std::max(r, 1e-6);
        std::vector<uint32_t> ring;
        for (int i = 0; i < n_around; i++) {
            double th = 2 * kPi * i / n_around;
            ring.push_back((uint32_t)m.v.size());
            m.v.push_back({x, y0 + r * std::cos(th), r * std::sin(th)});
        }
        rings.push_back(ring);
    }
    for (int s = 0; s < n_axial; s++)
        for (int i = 0; i < n_around; i++) {
            int j = (i + 1) % n_around;
            uint32_t a = rings[s][i], b = rings[s][j], c = rings[s + 1][j], d = rings[s + 1][i];
            m.t.push_back({a, b, c});
            m.t.push_back({a, c, d});
        }
    // End caps (fans). Nose at x0 faces -X, tail at x1 faces +X.
    for (int end = 0; end < 2; end++) {
        auto& ring = end == 0 ? rings.front() : rings.back();
        Vec3 c{};
        for (uint32_t id : ring) c += m.v[id];
        c = c / (double)ring.size();
        uint32_t cid = (uint32_t)m.v.size();
        m.v.push_back(c);
        for (int i = 0; i < n_around; i++) {
            int j = (i + 1) % n_around;
            if (end == 0) m.t.push_back({cid, ring[j], ring[i]});
            else m.t.push_back({cid, ring[i], ring[j]});
        }
    }
}

Mesh make_sphere(double scale) {
    Mesh m;
    double r = scale * 0.5;
    int n_lat = 24, n_lon = 32;
    for (int i = 0; i <= n_lat; i++) {
        double phi = kPi * i / n_lat; // 0 at +Y pole
        for (int j = 0; j < n_lon; j++) {
            double th = 2 * kPi * j / n_lon;
            m.v.push_back({r * std::sin(phi) * std::cos(th), r * std::cos(phi),
                           r * std::sin(phi) * std::sin(th)});
        }
    }
    for (int i = 0; i < n_lat; i++)
        for (int j = 0; j < n_lon; j++) {
            int j1 = (j + 1) % n_lon;
            uint32_t a = i * n_lon + j, b = i * n_lon + j1, c = (i + 1) * n_lon + j1, d = (i + 1) * n_lon + j;
            m.t.push_back({a, b, c});
            m.t.push_back({a, c, d});
        }
    return weld(m.v, m.t);
}

Mesh make_cylinder(double scale) {
    // Axis along Y, diameter = scale, height = 4*scale (long enough that the
    // mid-height surface pressure approaches the 2D potential-flow value).
    Mesh m;
    double r = scale * 0.5, h = 4.0 * scale;
    int n_around = 48, n_axial = 16;
    std::vector<std::vector<uint32_t>> rings;
    for (int s = 0; s <= n_axial; s++) {
        double y = -h / 2 + h * s / n_axial;
        std::vector<uint32_t> ring;
        for (int i = 0; i < n_around; i++) {
            double th = 2 * kPi * i / n_around;
            ring.push_back((uint32_t)m.v.size());
            m.v.push_back({r * std::cos(th), y, r * std::sin(th)});
        }
        rings.push_back(ring);
    }
    for (int s = 0; s < n_axial; s++)
        for (int i = 0; i < n_around; i++) {
            int j = (i + 1) % n_around;
            uint32_t a = rings[s][i], b = rings[s][j], c = rings[s + 1][j], d = rings[s + 1][i];
            m.t.push_back({a, c, b});
            m.t.push_back({a, d, c});
        }
    for (int end = 0; end < 2; end++) {
        auto& ring = end == 0 ? rings.front() : rings.back();
        uint32_t cid = (uint32_t)m.v.size();
        m.v.push_back({0, end == 0 ? -h / 2 : h / 2, 0});
        for (int i = 0; i < n_around; i++) {
            int j = (i + 1) % n_around;
            if (end == 0) m.t.push_back({cid, ring[i], ring[j]}); // -Y
            else m.t.push_back({cid, ring[j], ring[i]});          // +Y
        }
    }
    return weld(m.v, m.t);
}

Mesh make_cube(double scale) {
    Mesh m;
    double s = scale * 0.5;
    int n = 6; // subdivisions per face edge (better panel behaviour than 12 tris)
    // Each face: origin corner, u axis, v axis, outward normal = u x v.
    struct Face { Vec3 o, u, v; };
    Face faces[6] = {
        {{ s, -s, -s}, {0, 0, 2 * s}, {0, 2 * s, 0}},   // +X: u x v = +X? z cross y = -x -> fixed below
        {{-s, -s,  s}, {0, 0, -2 * s}, {0, 2 * s, 0}},  // -X
        {{-s,  s, -s}, {2 * s, 0, 0}, {0, 0, 2 * s}},   // +Y: x cross z = -y -> swapped below
        {{-s, -s,  s}, {2 * s, 0, 0}, {0, 0, -2 * s}},  // -Y
        {{-s, -s,  s}, {2 * s, 0, 0}, {0, 2 * s, 0}},   // +Z
        {{ s, -s, -s}, {-2 * s, 0, 0}, {0, 2 * s, 0}},  // -Z
    };
    // Ensure u x v points outward by construction check against face center.
    for (auto& f : faces) {
        Vec3 center = f.o + (f.u + f.v) * 0.5;
        if (dot(cross(f.u, f.v), center) < 0) std::swap(f.u, f.v);
        std::vector<std::vector<uint32_t>> grid;
        for (int i = 0; i <= n; i++) {
            std::vector<uint32_t> row;
            for (int j = 0; j <= n; j++) {
                row.push_back((uint32_t)m.v.size());
                m.v.push_back(f.o + f.u * ((double)i / n) + f.v * ((double)j / n));
            }
            grid.push_back(row);
        }
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) {
                uint32_t a = grid[i][j], b = grid[i + 1][j], c = grid[i + 1][j + 1], d = grid[i][j + 1];
                m.t.push_back({a, b, c});
                m.t.push_back({a, c, d});
            }
    }
    return weld(m.v, m.t);
}

Mesh make_wing(double scale) {
    Mesh m;
    double root = scale / 6.0;
    add_wing(m, scale, root, root * 0.5, root * 0.35, 0, -root * 0.35, 0, 20, 22);
    return weld(m.v, m.t);
}

Mesh make_airfoil(double scale) {
    Mesh m;
    add_wing(m, scale * 0.6, scale, scale, 0, 0, -scale * 0.5, 0, 8, 28);
    return weld(m.v, m.t);
}

Mesh make_aircraft(double scale) {
    Mesh m;
    double fus_len = scale * 0.95;
    // Fuselage: nose at -fus_len/2 (small radius), tail tapered up slightly.
    add_tube(m, -fus_len * 0.5, fus_len * 0.5, scale * 0.012, scale * 0.02, 0, 22, 26, 2.2);
    // Main wing: span = scale, root chord scale/6, slight sweep, mounted low-mid.
    double root = scale / 6.0;
    add_wing(m, scale, root, root * 0.5, root * 0.4, -scale * 0.01, -root * 0.45, 0, 20, 20);
    // Horizontal tail.
    double hroot = scale * 0.09;
    add_wing(m, scale * 0.36, hroot, hroot * 0.6, hroot * 0.3, scale * 0.015,
             fus_len * 0.5 - hroot * 1.15, 0, 10, 14);
    // Vertical tail: wing extrusion rotated to vertical (span along +Y).
    {
        Mesh vt;
        double vroot = scale * 0.11;
        add_wing(vt, scale * 0.22, vroot, vroot * 0.55, vroot * 0.55, 0, 0, 0, 8, 14);
        // Map (x,y,z) -> (x + xoff, z + span/2 + yoff, y): span becomes height.
        double xoff = fus_len * 0.5 - vroot * 1.25;
        uint32_t base = (uint32_t)m.v.size();
        for (auto& p : vt.v) m.v.push_back({p.x + xoff, p.z + scale * 0.11 + scale * 0.01, p.y});
        for (auto& tr : vt.t) m.t.push_back({tr[0] + base, tr[1] + base, tr[2] + base});
        // Note: this rotation (det +1? x->x, y->z, z->y is a reflection) flips
        // winding; reverse each vertical-tail triangle to restore outward normals.
        for (size_t i = m.t.size() - vt.t.size(); i < m.t.size(); i++)
            std::swap(m.t[i][1], m.t[i][2]);
    }
    return weld(m.v, m.t);
}

} // namespace

extern "C" int aero_mesh_load(const char* format, const unsigned char* data, size_t len) {
    if (!format || !data || len == 0) { set_error("mesh_load: null/empty input"); return -1; }
    std::string fmt = lower_str(format);
    if (!fmt.empty() && fmt[0] == '.') fmt.erase(fmt.begin());
    Mesh m;
    bool ok = false;
    if (fmt == "stl") ok = load_stl(data, len, m);
    else if (fmt == "obj") ok = load_obj(data, len, m);
    else if (fmt == "ply") ok = load_ply(data, len, m);
    else if (fmt == "3mf") ok = load_3mf(data, len, m);
    else { set_error("mesh_load: unknown format '" + fmt + "'"); return -1; }
    if (!ok || m.t.empty()) { set_error("mesh_load: failed to parse " + fmt); return -1; }
    return mesh_add(std::move(m));
}

extern "C" int aero_mesh_sample(const char* kind, double scale) {
    if (!kind || scale <= 0) { set_error("mesh_sample: bad arguments"); return -1; }
    std::string k = lower_str(kind);
    Mesh m;
    if (k == "wing") m = make_wing(scale);
    else if (k == "aircraft") m = make_aircraft(scale);
    else if (k == "sphere") m = make_sphere(scale);
    else if (k == "cylinder") m = make_cylinder(scale);
    else if (k == "cube") m = make_cube(scale);
    else if (k == "airfoil") m = make_airfoil(scale);
    else { set_error("mesh_sample: unknown kind '" + k + "'"); return -1; }
    if (m.t.empty()) { set_error("mesh_sample: generation failed"); return -1; }
    return mesh_add(std::move(m));
}

extern "C" void aero_mesh_free(int h) {
    std::lock_guard<std::mutex> lk(g_mu);
    g_meshes.erase(h);
}
extern "C" int aero_mesh_vertex_count(int h) {
    Mesh* m = mesh_get(h);
    return m ? (int)m->v.size() : -1;
}
extern "C" int aero_mesh_triangle_count(int h) {
    Mesh* m = mesh_get(h);
    return m ? (int)m->t.size() : -1;
}
extern "C" void aero_mesh_copy(int h, float* positions, unsigned int* indices) {
    Mesh* m = mesh_get(h);
    if (!m) return;
    if (positions)
        for (size_t i = 0; i < m->v.size(); i++) {
            positions[3 * i] = (float)m->v[i].x;
            positions[3 * i + 1] = (float)m->v[i].y;
            positions[3 * i + 2] = (float)m->v[i].z;
        }
    if (indices)
        for (size_t i = 0; i < m->t.size(); i++)
            for (int k = 0; k < 3; k++) indices[3 * i + k] = m->t[i][k];
}

extern "C" void aero_mesh_stats(int h, double stats[16]) {
    for (int i = 0; i < 16; i++) stats[i] = 0;
    Mesh* m = mesh_get(h);
    if (!m || m->v.empty()) return;
    Vec3 mn = m->v[0], mx = m->v[0];
    for (auto& p : m->v) {
        mn.x = std::min(mn.x, p.x); mn.y = std::min(mn.y, p.y); mn.z = std::min(mn.z, p.z);
        mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z);
    }
    double area = 0;
    long degenerate = 0;
    std::unordered_map<uint64_t, int> edge_count;
    edge_count.reserve(m->t.size() * 3);
    // Union-find over vertices for connected components (by shared vertices).
    std::vector<uint32_t> parent(m->v.size());
    for (size_t i = 0; i < parent.size(); i++) parent[i] = (uint32_t)i;
    std::function<uint32_t(uint32_t)> find = [&](uint32_t a) {
        while (parent[a] != a) { parent[a] = parent[parent[a]]; a = parent[a]; }
        return a;
    };
    std::vector<char> used(m->v.size(), 0);
    for (auto& tr : m->t) {
        const Vec3& a = m->v[tr[0]]; const Vec3& b = m->v[tr[1]]; const Vec3& c = m->v[tr[2]];
        double ar = 0.5 * norm(cross(b - a, c - a));
        area += ar;
        if (ar < 1e-16) degenerate++;
        for (int e = 0; e < 3; e++) {
            uint32_t u = tr[e], w = tr[(e + 1) % 3];
            uint64_t key = (uint64_t)std::min(u, w) << 32 | std::max(u, w);
            edge_count[key]++;
            used[u] = 1;
            uint32_t ru = find(u), rw = find(w);
            if (ru != rw) parent[ru] = rw;
        }
    }
    long boundary = 0, nonmanifold = 0;
    for (auto& kv : edge_count) {
        if (kv.second == 1) boundary++;
        else if (kv.second > 2) nonmanifold++;
    }
    std::unordered_map<uint32_t, int> roots;
    for (size_t i = 0; i < m->v.size(); i++) if (used[i]) roots[find((uint32_t)i)] = 1;
    bool watertight = boundary == 0 && nonmanifold == 0 && !m->t.empty();
    Vec3 cen = mesh_centroid(*m);
    stats[0] = mn.x; stats[1] = mn.y; stats[2] = mn.z;
    stats[3] = mx.x; stats[4] = mx.y; stats[5] = mx.z;
    stats[6] = area;
    stats[7] = watertight ? mesh_signed_volume(*m) : 0.0;
    stats[8] = cen.x; stats[9] = cen.y; stats[10] = cen.z;
    stats[11] = (double)roots.size();
    stats[12] = (double)degenerate;
    stats[13] = (double)nonmanifold;
    stats[14] = (double)boundary;
    stats[15] = watertight ? 1.0 : 0.0;
}
