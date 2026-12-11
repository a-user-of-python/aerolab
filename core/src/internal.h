// Internal shared types for AeroLab core. Not part of the public C API.
#ifndef AEROLAB_INTERNAL_H
#define AEROLAB_INTERNAL_H
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace aero {

struct Vec3 {
    double x = 0, y = 0, z = 0;
    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
};
inline double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm(const Vec3& a) { return std::sqrt(dot(a, a)); }
inline Vec3 normalized(const Vec3& a) { double n = norm(a); return n > 0 ? a / n : Vec3{}; }

struct Mesh {
    std::vector<Vec3> v;
    std::vector<std::array<uint32_t, 3>> t;
};

Mesh* mesh_get(int h);
int mesh_add(Mesh&& m);
void set_error(const std::string& msg);

// Volume centroid if closed with nonzero signed volume, else area-weighted centroid.
Vec3 mesh_centroid(const Mesh& m);
double mesh_signed_volume(const Mesh& m);
bool mesh_is_closed(const Mesh& m);

// Dense linear solve A x = b (A row-major n*n, destroyed; b destroyed -> x in x).
// Gaussian elimination with partial pivoting. Returns false if singular.
bool solve_dense(std::vector<double>& A, std::vector<double>& b, std::vector<double>& x, int n);

constexpr double kPi = 3.14159265358979323846;
inline double deg2rad(double d) { return d * kPi / 180.0; }
inline double rad2deg(double r) { return r * 180.0 / kPi; }

} // namespace aero
#endif
