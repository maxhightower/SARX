// Articulated-skeleton part of the anatomy solver (SARX-4R1).
//
// Three pieces live here, all operating on the one authoritative AnatomyBody:
//
//  1. Skin frames. For an articulated body the stress-free placement of every
//     voxel is its linear-blend-skinned placement under the *current*
//     skeleton: the rig pose while the voxel is rig-driven, the physical bone
//     fragment frames once it is not. Face bonds then hold neighbouring
//     corners at the offset that placement implies instead of at zero, so a
//     posed body entering the dynamic solver is already at rest and passive
//     joints are not sprung back towards the bind pose.
//  2. Rigid ball joints between bone fragments, solved with each fragment's
//     true mass and inertia about the rig pivot (linear and angular momentum
//     are exchanged, never created).
//  3. Passive joint limits from the authored ranges.

#include "sarx/anatomy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>
#include <tuple>

namespace sarx {
namespace {

constexpr std::uint32_t kNone32 = 0xFFFFFFFFu;
constexpr double kPiA = 3.14159265358979323846;
using Quat4 = std::array<double, 4>;
using M3 = std::array<double, 9>;  // column-major

Vec3 mul(const M3& R, const Vec3& x) {
    return {R[0] * x.x + R[3] * x.y + R[6] * x.z, R[1] * x.x + R[4] * x.y + R[7] * x.z, R[2] * x.x + R[5] * x.y + R[8] * x.z};
}
Vec3 mul_t(const M3& R, const Vec3& x) {
    return {R[0] * x.x + R[1] * x.y + R[2] * x.z, R[3] * x.x + R[4] * x.y + R[5] * x.z, R[6] * x.x + R[7] * x.y + R[8] * x.z};
}
M3 matmul(const M3& a, const M3& b) {
    M3 c{};
    for (int col = 0; col < 3; ++col)
        for (int row = 0; row < 3; ++row)
            c[col * 3 + row] = a[row] * b[col * 3] + a[3 + row] * b[col * 3 + 1] + a[6 + row] * b[col * 3 + 2];
    return c;
}
M3 transpose(const M3& a) { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
bool invert(const M3& a, M3& out) {
    const double c00 = a[4] * a[8] - a[7] * a[5], c01 = a[7] * a[2] - a[1] * a[8], c02 = a[1] * a[5] - a[4] * a[2];
    const double det = a[0] * c00 + a[3] * c01 + a[6] * c02;
    if (std::abs(det) < 1e-30) return false;
    const double inv = 1.0 / det;
    out = {c00 * inv, c01 * inv, c02 * inv,
           (a[6] * a[5] - a[3] * a[8]) * inv, (a[0] * a[8] - a[6] * a[2]) * inv, (a[3] * a[2] - a[0] * a[5]) * inv,
           (a[3] * a[7] - a[6] * a[4]) * inv, (a[6] * a[1] - a[0] * a[7]) * inv, (a[0] * a[4] - a[3] * a[1]) * inv};
    return true;
}
M3 skew_sandwich(const Vec3& r, const M3& iinv) {
    // -[r]x * Iinv * [r]x  (symmetric positive semi-definite)
    const M3 rx{0, r.z, -r.y, -r.z, 0, r.x, r.y, -r.x, 0};
    const M3 t = matmul(matmul(rx, iinv), rx);
    M3 out;
    for (int i = 0; i < 9; ++i) out[static_cast<std::size_t>(i)] = -t[static_cast<std::size_t>(i)];
    return out;
}
M3 rotation_from_vector(const Vec3& w) {
    const double a = length(w);
    if (a < 1e-12) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const Vec3 k = w / a;
    const double c = std::cos(a), s = std::sin(a), t = 1.0 - c;
    return {t * k.x * k.x + c, t * k.x * k.y + s * k.z, t * k.x * k.z - s * k.y,
            t * k.x * k.y - s * k.z, t * k.y * k.y + c, t * k.y * k.z + s * k.x,
            t * k.x * k.z + s * k.y, t * k.y * k.z - s * k.x, t * k.z * k.z + c};
}
Quat4 quat_from_matrix(const M3& m) {
    const double tr = m[0] + m[4] + m[8];
    Quat4 q{};
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {(m[5] - m[7]) / s, (m[6] - m[2]) / s, (m[1] - m[3]) / s, 0.25 * s};
    } else if (m[0] > m[4] && m[0] > m[8]) {
        const double s = std::sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        q = {0.25 * s, (m[3] + m[1]) / s, (m[6] + m[2]) / s, (m[5] - m[7]) / s};
    } else if (m[4] > m[8]) {
        const double s = std::sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        q = {(m[3] + m[1]) / s, 0.25 * s, (m[7] + m[5]) / s, (m[6] - m[2]) / s};
    } else {
        const double s = std::sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        q = {(m[6] + m[2]) / s, (m[7] + m[5]) / s, 0.25 * s, (m[1] - m[3]) / s};
    }
    const double len = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (len < 1e-12) return {0, 0, 0, 1};
    return {q[0] / len, q[1] / len, q[2] / len, q[3] / len};
}
M3 quat_to_matrix(const Quat4& q) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    return {1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w),
            2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w),
            2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)};
}
// Rotation vector (axis * angle) of a rotation matrix.
Vec3 rotation_vector(const M3& R) {
    const Quat4 q = quat_from_matrix(R);
    const double s = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2]);
    if (s < 1e-12) return {};
    double angle = 2.0 * std::atan2(s, q[3]);
    if (angle > 3.14159265358979323846) angle -= 2.0 * 3.14159265358979323846;
    return Vec3{q[0], q[1], q[2]} * (angle / s);
}
// Warm-started polar rotation (Mueller et al. 2016).
void extract_rotation(const M3& A, Quat4& q, int iterations) {
    for (int it = 0; it < iterations; ++it) {
        const M3 R = quat_to_matrix(q);
        Vec3 omega{};
        double denom = 0.0;
        for (int c = 0; c < 3; ++c) {
            const Vec3 r{R[c * 3], R[c * 3 + 1], R[c * 3 + 2]};
            const Vec3 a{A[c * 3], A[c * 3 + 1], A[c * 3 + 2]};
            omega += cross(r, a);
            denom += dot(r, a);
        }
        omega = omega / (std::abs(denom) + 1e-9);
        const double w = length(omega);
        if (w < 1e-7) break;
        const Vec3 axis = omega / w;
        const double s = std::sin(0.5 * w), c = std::cos(0.5 * w);
        const Quat4 dq{axis.x * s, axis.y * s, axis.z * s, c};
        Quat4 nq{dq[3] * q[0] + dq[0] * q[3] + dq[1] * q[2] - dq[2] * q[1], dq[3] * q[1] - dq[0] * q[2] + dq[1] * q[3] + dq[2] * q[0],
                 dq[3] * q[2] + dq[0] * q[1] - dq[1] * q[0] + dq[2] * q[3], dq[3] * q[3] - dq[0] * q[0] - dq[1] * q[1] - dq[2] * q[2]};
        const double len = std::sqrt(nq[0] * nq[0] + nq[1] * nq[1] + nq[2] * nq[2] + nq[3] * nq[3]);
        for (auto& e : nq) e /= len;
        q = nq;
    }
}
JointTransform inverse(const JointTransform& a) {
    JointTransform out;
    M3 inv;
    if (!invert(a.m, inv)) return out;
    out.m = inv;
    out.t = mul(inv, a.t) * -1.0;
    return out;
}
std::array<float, 9> orthonormal(const std::array<float, 9>& m) {
    Vec3 x{m[0], m[1], m[2]}, y{m[3], m[4], m[5]};
    const double lx = length(x);
    if (lx < 1e-9) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
    x = x / lx;
    y = y - x * dot(x, y);
    const double ly = length(y);
    if (ly < 1e-9) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
    y = y / ly;
    Vec3 z = cross(x, y);
    if (dot(z, Vec3{m[6], m[7], m[8]}) < 0.0) z = z * -1.0;
    return {static_cast<float>(x.x), static_cast<float>(x.y), static_cast<float>(x.z), static_cast<float>(y.x), static_cast<float>(y.y), static_cast<float>(y.z),
            static_cast<float>(z.x), static_cast<float>(z.y), static_cast<float>(z.z)};
}

} // namespace

JointTransform AnatomyBody::cluster_transform(const BoneCluster& c) const {
    JointTransform x;
    x.m = c.R;
    x.t = c.com - mul(c.R, c.rest_com);
    return x;
}

void AnatomyBody::seed_cluster_frame(BoneCluster& c) {
    // Frame of a fragment that has not been shape-matched yet, from the
    // corners of one of its own voxels (exact while the fragment is rigid).
    if (c.voxels.empty()) return;
    const std::uint32_t v0 = c.voxels.front();
    const std::size_t b0 = static_cast<std::size_t>(v0) * 8;
    Vec3 ex{px_[b0 + 1] - px_[b0], py_[b0 + 1] - py_[b0], pz_[b0 + 1] - pz_[b0]};
    Vec3 ey{px_[b0 + 2] - px_[b0], py_[b0 + 2] - py_[b0], pz_[b0 + 2] - pz_[b0]};
    ex = length(ex) > 1e-9 ? normalized(ex) : Vec3{1, 0, 0};
    ey = ey - ex * dot(ey, ex);
    ey = length(ey) > 1e-9 ? normalized(ey) : normalized(cross(ex, std::abs(ex.x) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0}));
    const Vec3 ez = cross(ex, ey);
    c.R = {ex.x, ex.y, ex.z, ey.x, ey.y, ey.z, ez.x, ez.y, ez.z};
    c.q = quat_from_matrix(c.R);
    c.com = voxel_center(v0) - mul(c.R, c.rest_offsets.front());
}

void AnatomyBody::move_cluster(BoneCluster& c, const Vec3& dx, const Vec3& dtheta) {
    // Rigid motion of the segment about its centre of mass: the fragment's
    // own voxels in full, the tissue that follows it by its skin weight.
    const M3 Rd = rotation_from_vector(dtheta);
    const Vec3 centre = c.com + mul(c.R, c.seg_rest_com - c.rest_com);
    auto moved = [&](const Vec3& x) { return centre + mul(Rd, x - centre) + dx; };
    for (const auto v : c.voxels) {
        if (kinematic_[v]) continue;
        const std::size_t b = static_cast<std::size_t>(v) * 8;
        for (std::size_t p = b; p < b + 8; ++p) {
            const Vec3 x = moved(Vec3{px_[p], py_[p], pz_[p]});
            px_[p] = static_cast<float>(x.x);
            py_[p] = static_cast<float>(x.y);
            pz_[p] = static_cast<float>(x.z);
        }
    }
    for (const auto& f : c.followers) {
        if (kinematic_[f.first]) continue;
        const std::size_t b = static_cast<std::size_t>(f.first) * 8;
        const double w = f.second;
        for (std::size_t p = b; p < b + 8; ++p) {
            const Vec3 x0{px_[p], py_[p], pz_[p]};
            const Vec3 x = x0 + (moved(x0) - x0) * w;
            px_[p] = static_cast<float>(x.x);
            py_[p] = static_cast<float>(x.y);
            pz_[p] = static_cast<float>(x.z);
        }
    }
    c.com = moved(c.com);
    c.R = matmul(Rd, c.R);
    c.q = quat_from_matrix(c.R);
}

bool AnatomyBody::ground_contact_rigid(BoneCluster& c, double mu) {
    // Positional contact of one rigid fragment with the ground plane: the
    // deepest corner is brought back to the surface by the translation and
    // rotation a normal impulse at that corner gives the segment. (Lifting
    // the whole fragment by the penetration depth, the first version of this
    // step, threw tissue upward at 13-35 m/s when a long bone struck the
    // ground at an angle: SARX-4R1 second-rig trace.)
    // All penetrating corners are solved together (averaged): taking only the
    // deepest one rocks a bone lying flat between its two ends.
    bool any = false;
    const Vec3 n{0.0, 1.0, 0.0};
    for (int pass = 0; pass < 4; ++pass) {
        const Vec3 centre = c.com + mul(c.R, c.seg_rest_com - c.rest_com);
        const M3 inv_i = matmul(matmul(c.R, c.seg_inv_inertia_rest), transpose(c.R));
        Vec3 dx{}, dtheta{};
        double deepest = 0.0;
        std::size_t count = 0;
        for (const auto v : c.voxels) {
            if (kinematic_[v]) continue;
            const std::size_t b = static_cast<std::size_t>(v) * 8;
            for (std::size_t p = b; p < b + 8; ++p) {
                const double d = static_cast<double>(ground_floor_[v]) - py_[p];
                if (d <= 1e-6) continue;
                const Vec3 r = Vec3{px_[p], py_[p], pz_[p]} - centre;
                const Vec3 rn = cross(r, n);
                const Vec3 irn = mul(inv_i, rn);
                const double w = c.seg_inv_mass + dot(rn, irn);
                if (w <= 0.0) continue;
                const double lambda = d / w;
                dx += n * (lambda * c.seg_inv_mass);
                dtheta += irn * lambda;
                deepest = std::max(deepest, d);
                ++count;
            }
        }
        if (count == 0) break;
        const double inv = 1.0 / static_cast<double>(count);
        move_cluster(c, dx * inv, dtheta * inv);
        any = true;
        if (deepest < 1e-4) break;
    }
    if (any && mu > 0.0) {
        // Friction at the contact (SARX-4R2: without it the contact turned
        // the limit solve's rotation of a toe into the floor into sideways
        // motion every substep, and the foot never came to rest). Removes a
        // fraction mu of the tangential travel of the corners on the floor
        // this substep, through the same rigid response as the normal.
        const Vec3 centre = c.com + mul(c.R, c.seg_rest_com - c.rest_com);
        const M3 inv_i = matmul(matmul(c.R, c.seg_inv_inertia_rest), transpose(c.R));
        Vec3 dx{}, dtheta{};
        std::size_t count = 0;
        for (const auto v : c.voxels) {
            if (kinematic_[v]) continue;
            const std::size_t b = static_cast<std::size_t>(v) * 8;
            for (std::size_t p = b; p < b + 8; ++p) {
                if (py_[p] > ground_floor_[v] + 1e-4f) continue;
                const Vec3 r = Vec3{px_[p], py_[p], pz_[p]} - centre;
                const Vec3 slip{px_[p] - ox_[p], 0.0, pz_[p] - oz_[p]};
                for (const Vec3 t : {Vec3{1, 0, 0}, Vec3{0, 0, 1}}) {
                    const double d = dot(slip, t);
                    if (std::fabs(d) < 1e-9) continue;
                    const Vec3 rt = cross(r, t);
                    const Vec3 irt = mul(inv_i, rt);
                    const double w = c.seg_inv_mass + dot(rt, irt);
                    if (w <= 0.0) continue;
                    const double lambda = -mu * d / w;
                    dx += t * (lambda * c.seg_inv_mass);
                    dtheta += irt * lambda;
                }
                ++count;
            }
        }
        if (count > 0) {
            const double inv = 1.0 / static_cast<double>(count);
            move_cluster(c, dx * inv, dtheta * inv);
        }
    }
    return any;
}

void AnatomyBody::damp_joint_velocities(double beta) {
    if (beta <= 0.0) return;
    auto centre_of = [&](const BoneCluster& c) { return c.com + mul(c.R, c.seg_rest_com - c.rest_com); };
    // Angular velocity of a fragment from its bone corners (rigid body fit).
    auto omega_of = [&](const BoneCluster& c) {
        Vec3 cv{}, cx{};
        double m = 0.0;
        for (const auto v : c.voxels) {
            const double mv = 1.0 / voxel_inv_mass_[v];
            const std::size_t b = static_cast<std::size_t>(v) * 8;
            for (std::size_t p = b; p < b + 8; ++p) {
                cv += Vec3{vx_[p], vy_[p], vz_[p]} * (mv / 8.0);
                cx += Vec3{px_[p], py_[p], pz_[p]} * (mv / 8.0);
            }
            m += mv;
        }
        cv = cv / m; cx = cx / m;
        Vec3 L{};
        for (const auto v : c.voxels) {
            const double mv = 1.0 / voxel_inv_mass_[v] / 8.0;
            const std::size_t b = static_cast<std::size_t>(v) * 8;
            for (std::size_t p = b; p < b + 8; ++p)
                L += cross(Vec3{px_[p], py_[p], pz_[p]} - cx, Vec3{vx_[p], vy_[p], vz_[p]} - cv) * mv;
        }
        return mul(matmul(matmul(c.R, c.inv_inertia_rest), transpose(c.R)), L);
    };
    auto spin = [&](const BoneCluster& c, const Vec3& dw) {
        const Vec3 o = centre_of(c);
        auto apply = [&](std::uint32_t v, double w) {
            const std::size_t b = static_cast<std::size_t>(v) * 8;
            for (std::size_t p = b; p < b + 8; ++p) {
                const Vec3 dv = cross(dw, Vec3{px_[p], py_[p], pz_[p]} - o) * w;
                vx_[p] += static_cast<float>(dv.x); vy_[p] += static_cast<float>(dv.y); vz_[p] += static_cast<float>(dv.z);
            }
        };
        for (const auto v : c.voxels) if (!kinematic_[v]) apply(v, 1.0);
        for (const auto& f : c.followers) if (!kinematic_[f.first]) apply(f.first, f.second);
    };
    for (const auto& j : bone_joints_) {
        if (!j.pivot) continue;
        BoneCluster& A = bone_clusters_[j.a];
        BoneCluster& B = bone_clusters_[j.b];
        if (A.kinematic || A.pinned || B.kinematic || B.pinned || A.voxels.size() < 2 || B.voxels.size() < 2) continue;
        const Vec3 rel = omega_of(B) - omega_of(A);
        const M3 ia = matmul(matmul(A.R, A.seg_inv_inertia_rest), transpose(A.R));
        const M3 ib = matmul(matmul(B.R, B.seg_inv_inertia_rest), transpose(B.R));
        M3 sum, sinv;
        for (int i = 0; i < 9; ++i) sum[static_cast<std::size_t>(i)] = ia[static_cast<std::size_t>(i)] + ib[static_cast<std::size_t>(i)];
        if (!invert(sum, sinv)) continue;
        const Vec3 tau = mul(sinv, rel * beta);
        spin(A, mul(ia, tau));
        spin(B, mul(ib, tau) * -1.0);
    }
}

void AnatomyBody::solve_bone_joints_rigid() {
    last_joint_gap_ = 0.0;
    const double max_err = h_;  // bounded correction per sweep
    for (auto& j : bone_joints_) {
        BoneCluster& A = bone_clusters_[j.a];
        BoneCluster& B = bone_clusters_[j.b];
        const bool fa = A.kinematic || A.pinned, fb = B.kinematic || B.pinned;
        if (fa && fb) {
            // While the rig holds both fragments the joint only records where
            // the rig keeps the anchors relative to each other: zero for a
            // pure pivot, non-zero for rigs that also translate the joint
            // (the second rig's toes). The joint later holds that offset.
            j.bias = mul_t(A.R, (B.com + mul(B.R, j.rest_anchor - B.rest_com)) - (A.com + mul(A.R, j.rest_anchor - A.rest_com)));
            j.calibrated = true;
            continue;
        }
        // Lever arms from the segment centres of mass.
        const Vec3 ra = mul(A.R, j.rest_anchor - A.seg_rest_com);
        const Vec3 rb = mul(B.R, j.rest_anchor - B.seg_rest_com);
        const Vec3 gap = (B.com + mul(B.R, j.rest_anchor - B.rest_com)) - (A.com + mul(A.R, j.rest_anchor - A.rest_com));
        if (!j.calibrated) {
            j.calibrated = true;
            j.bias = j.pivot ? Vec3{} : mul_t(A.R, gap);
        }
        Vec3 err = gap - mul(A.R, j.bias);
        const double e = length(err);
        last_joint_gap_ = std::max(last_joint_gap_, e);
        if (e < 1e-9) continue;
        if (joint_trace_ && e > 0.02)
            std::fprintf(joint_trace_, "gap\t%s-%s\t%.4f\tsizes %zu/%zu followers %zu/%zu segmass %.3f/%.3f pivot %d\n", joint_names_[A.joint].c_str(), joint_names_[B.joint].c_str(), e, A.voxels.size(), B.voxels.size(),
                A.followers.size(), B.followers.size(), A.seg_inv_mass > 0 ? 1.0 / A.seg_inv_mass : 0.0, B.seg_inv_mass > 0 ? 1.0 / B.seg_inv_mass : 0.0, j.pivot ? 1 : 0);
        if (e > max_err) err = err * (max_err / e);
        const double wa = fa ? 0.0 : A.seg_inv_mass, wb = fb ? 0.0 : B.seg_inv_mass;
        M3 ia{}, ib{};
        if (!fa) ia = matmul(matmul(A.R, A.seg_inv_inertia_rest), transpose(A.R));
        if (!fb) ib = matmul(matmul(B.R, B.seg_inv_inertia_rest), transpose(B.R));
        M3 K = {wa + wb, 0, 0, 0, wa + wb, 0, 0, 0, wa + wb};
        if (!fa) { const M3 s = skew_sandwich(ra, ia); for (int i = 0; i < 9; ++i) K[static_cast<std::size_t>(i)] += s[static_cast<std::size_t>(i)]; }
        if (!fb) { const M3 s = skew_sandwich(rb, ib); for (int i = 0; i < 9; ++i) K[static_cast<std::size_t>(i)] += s[static_cast<std::size_t>(i)]; }
        M3 Kinv;
        if (!invert(K, Kinv)) continue;
        const Vec3 lambda = mul(Kinv, err);
        if (!fa) move_cluster(A, lambda * wa, mul(ia, cross(ra, lambda)));
        if (!fb) move_cluster(B, lambda * -wb, mul(ib, cross(rb, lambda)) * -1.0);
    }
}

// Rotation (parent rest axes) that brings the child of pivot joint `j` back
// inside its passive range; zero when it is inside.
Vec3 AnatomyBody::limit_excess(const BoneJoint& j) const {
    const BoneCluster& P = bone_clusters_[j.flip ? j.b : j.a];
    const BoneCluster& C = bone_clusters_[j.flip ? j.a : j.b];
    const M3 rel = matmul(transpose(P.R), C.R);  // child relative to parent, rest axes
    int authored = 0;
    const AnatomyJointLimit* single = nullptr;
    for (const auto& l : joint_limits_)
        if (l.joint == j.child) { ++authored; single = &l; }
    Vec3 delta{};
    if (authored == 1) {
        // True hinge: the axis is shared by both fragments, and the angle
        // about it is the twist of the relative rotation.
        const Vec3 a = single->axis;
        const Vec3 ac = mul(rel, a);
        const Vec3 align = cross(ac, a);  // turns the child's axis onto the parent's
        const double sa = length(align);
        const double off = std::asin(std::min(1.0, sa));
        const double play = 0.08;  // off-axis play of a hinge (radians)
        if (off > play) delta += align * ((off - play) / sa);
        const Quat4 q = quat_from_matrix(rel);
        double ang = 2.0 * std::atan2(q[0] * a.x + q[1] * a.y + q[2] * a.z, q[3]);
        if (ang > kPiA) ang -= 2.0 * kPiA;
        if (ang < -kPiA) ang += 2.0 * kPiA;
        delta += a * (std::clamp(ang, single->lo, single->hi) - ang);
    } else {
        // Ball-type joint: ranges bound the components of the rotation
        // vector; the excess is mapped back to a physical rotation through
        // the left Jacobian of the exponential map (a correction that is not
        // aligned with the violation is a circulatory force and pumps energy;
        // SARX-4R1 trace).
        const Vec3 w = rotation_vector(rel);
        Vec3 excess{};
        Vec3 rest = w;
        for (const auto& l : joint_limits_) {
            if (l.joint != j.child) continue;
            const double c = dot(w, l.axis);
            rest -= l.axis * c;
            excess += l.axis * (c - std::clamp(c, l.lo, l.hi));
        }
        const double cone = authored > 0 ? 0.12 : default_swing_;
        const double off = length(rest);
        if (off > cone) excess += rest * ((off - cone) / off);
        if (length(excess) > 1e-9) {
            const double th = length(w);
            Vec3 d = excess * -1.0;
            if (th > 1e-6) {
                const Vec3 wx = cross(w, d);
                const Vec3 wxx = cross(w, wx);
                d = d + wx * ((1.0 - std::cos(th)) / (th * th)) + wxx * ((th - std::sin(th)) / (th * th * th));
            }
            delta = d;
        }
    }
    return delta;
}

// Passive joint limits: an internal couple between the two *segments* (bone
// fragment plus the tissue that follows it). Acting on the light bone
// fragments alone, the limit fought the tissue bonds and the ground contact
// and gained energy on impact (SARX-4R1 trace: +75% total energy in a
// full-body fall). The step per pass is bounded, like a ligament taking up load.
void AnatomyBody::solve_joint_limits() {
    static const double stiffness = std::getenv("SARX_DIAG_LIMIT_K") ? std::atof(std::getenv("SARX_DIAG_LIMIT_K")) : 0.3;
    static const double max_step = std::getenv("SARX_DIAG_LIMIT_STEP") ? std::atof(std::getenv("SARX_DIAG_LIMIT_STEP")) : 0.1;
    last_limit_excess_ = 0.0;
    for (auto& j : bone_joints_) {
        if (!j.pivot || j.child == kNoJoint) continue;
        BoneCluster& P = bone_clusters_[j.flip ? j.b : j.a];
        BoneCluster& C = bone_clusters_[j.flip ? j.a : j.b];
        const bool fp = P.kinematic || P.pinned, fc = C.kinematic || C.pinned;
        if (fp && fc) continue;
        const Vec3 delta = limit_excess(j);
        const double a = length(delta);
        last_limit_excess_ = std::max(last_limit_excess_, a);
        if (a < 1e-6) continue;
        const Vec3 ew = mul(P.R, delta) * (-std::min(a * stiffness, max_step) / a);  // the child turns by -ew
        M3 ip{}, ic{};
        if (!fp) ip = matmul(matmul(P.R, P.seg_inv_inertia_rest), transpose(P.R));
        if (!fc) ic = matmul(matmul(C.R, C.seg_inv_inertia_rest), transpose(C.R));
        M3 sum;
        for (int i = 0; i < 9; ++i) sum[static_cast<std::size_t>(i)] = ip[static_cast<std::size_t>(i)] + ic[static_cast<std::size_t>(i)];
        M3 sinv;
        if (!invert(sum, sinv)) continue;
        const Vec3 tau = mul(sinv, ew);
        if (!fp) move_cluster(P, {}, mul(ip, tau));
        if (!fc) move_cluster(C, {}, mul(ic, tau) * -1.0);
    }
}

void AnatomyBody::rebuild_skin_sources() {
    if (topology_dirty_) rebuild_components();
    if (bone_clusters_dirty_) rebuild_bone_clusters();
    skin_sources_dirty_ = false;
    const std::size_t n = tissue_.size();
    for (auto& c : bone_clusters_)
        if (!c.warm) seed_cluster_frame(c);

    const std::vector<EffEntry> old = std::move(eff_);
    const std::vector<std::array<std::int32_t, 4>> old_src = skin_src_;
    const std::vector<SoftFrame> old_soft = std::move(soft_frames_);
    eff_.clear();
    soft_frames_.clear();
    std::vector<std::uint32_t> old_soft_of(n, kNone32);
    for (std::uint32_t s = 0; s < old_soft.size(); ++s)
        for (const auto v : old_soft[s].voxels) old_soft_of[v] = s;

    // Fragments per component.
    std::vector<std::vector<std::uint32_t>> comp_clusters(components_.size());
    for (std::uint32_t ci = 0; ci < bone_clusters_.size(); ++ci) {
        const auto& c = bone_clusters_[ci];
        if (c.voxels.empty()) continue;
        comp_clusters[component_of_[c.voxels.front()]].push_back(ci);
    }
    std::vector<std::uint32_t> comp_soft(components_.size(), kNone32);
    std::map<std::tuple<int, std::uint32_t, std::uint16_t, std::int32_t>, std::int32_t> index;

    for (std::uint32_t v = 0; v < n; ++v) {
        skin_src_[v] = {-1, -1, -1, -1};
        if (!alive_[v] || rig_enabled_[v]) continue;
        const std::uint32_t comp = component_of_[v];
        const Vec3 rest = voxel_rest_center(v);
        for (int k = 0; k < 4; ++k) {
            const std::uint16_t jn = joints_[v][k];
            if (jn == kNoJoint || weights_[v][k] <= 0.0f) continue;
            const std::int32_t origin = old_src[v][k];
            // Reference frame: the nearest fragment of the same joint in the
            // island, else the nearest fragment of the closest ancestor joint,
            // else the island's nearest fragment, else its soft frame.
            std::uint32_t ref = kNone32;
            bool same = false;
            {
                const auto& list = comp_clusters[comp];
                auto nearest_of = [&](int joint) {
                    std::uint32_t best_c = kNone32;
                    double best_d = 1e300;
                    for (const auto ci : list) {
                        const auto& c = bone_clusters_[ci];
                        if (joint >= 0 && static_cast<int>(c.joint) != joint) continue;
                        const double d = length_squared(c.rest_com - rest);
                        if (d < best_d) { best_d = d; best_c = ci; }
                    }
                    return best_c;
                };
                ref = nearest_of(jn);
                same = ref != kNone32;
                for (int p = joint_parent_.empty() ? -1 : joint_parent_[jn]; ref == kNone32 && p >= 0; p = joint_parent_[static_cast<std::size_t>(p)]) ref = nearest_of(p);
                if (ref == kNone32) ref = nearest_of(-1);
            }
            bool soft = false;
            if (ref == kNone32) {
                soft = true;
                if (comp_soft[comp] == kNone32) {
                    comp_soft[comp] = static_cast<std::uint32_t>(soft_frames_.size());
                    SoftFrame sf;
                    sf.voxels = components_[comp].voxels;
                    const std::uint32_t prev = old_soft_of[sf.voxels.front()];
                    if (prev != kNone32) {
                        sf.q = old_soft[prev].q;
                        sf.X = old_soft[prev].X;
                    }
                    for (const auto u : sf.voxels) {
                        if (soft_ref_set_[u]) continue;
                        soft_ref_set_[u] = 1u;
                        soft_ref_x_[u] = target_x_[u];
                        soft_ref_y_[u] = target_y_[u];
                        soft_ref_z_[u] = target_z_[u];
                    }
                    Vec3 rc{};
                    for (const auto u : sf.voxels) rc += Vec3{soft_ref_x_[u], soft_ref_y_[u], soft_ref_z_[u]};
                    sf.ref_com = rc / static_cast<double>(sf.voxels.size());
                    soft_frames_.push_back(std::move(sf));
                }
                ref = comp_soft[comp];
            }
            const auto key = std::make_tuple(soft ? 1 : 0, ref, jn, origin);
            auto it = index.find(key);
            if (it == index.end()) {
                EffEntry e;
                e.soft = soft;
                e.ref = ref;
                e.joint = jn;
                const JointTransform e_old = origin >= 0 ? old[static_cast<std::size_t>(origin)].E : pose_[jn];
                const JointTransform x = soft ? soft_frames_[ref].X : cluster_transform(bone_clusters_[ref]);
                if (!soft && same) e.rel = JointTransform{};
                else e.rel = compose(inverse(x), e_old);
                e.E = compose(x, e.rel);
                it = index.emplace(key, static_cast<std::int32_t>(eff_.size())).first;
                eff_.push_back(e);
            }
            skin_src_[v][k] = it->second;
        }
    }

    // A bond carries the skeleton-implied rest offset only when both of its
    // voxels take their shape from frames that are tied to each other: the
    // same fragment, or fragments linked by a chain of live joints. Across
    // untied frames (two fragments of one fractured bone, released tissue
    // against rig-driven tissue) it is an ordinary lattice bond, so the
    // tissue there resists separation elastically and can tear.
    {
        std::vector<std::uint32_t> uf(bone_clusters_.size());
        for (std::uint32_t i = 0; i < uf.size(); ++i) uf[i] = i;
        auto find = [&](std::uint32_t x) {
            while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
            return x;
        };
        for (const auto& bj : bone_joints_) {
            if (!joints_solved_) break;
            const std::uint32_t ra = find(bj.a), rb = find(bj.b);
            if (ra != rb) uf[std::max(ra, rb)] = std::min(ra, rb);
        }
        // Group of a voxel: -1 rig, -2 mixed/untied, >= 0 a tied frame set.
        std::vector<std::int64_t> group(n, -1);
        std::vector<std::array<std::uint32_t, 4>> slot_ref(n);
        for (std::uint32_t v = 0; v < n; ++v) {
            slot_ref[v] = {kNone32, kNone32, kNone32, kNone32};
            if (!alive_[v]) continue;
            if (rig_enabled_[v]) {
                // A rig-driven voxel is tied to whatever its joints' (rig
                // following) fragments are tied to.
                std::int64_t g = -3;
                const Vec3 rest = voxel_rest_center(v);
                for (int k = 0; k < 4; ++k) {
                    const std::uint16_t jn = joints_[v][k];
                    if (jn == kNoJoint || weights_[v][k] <= 0.0f) continue;
                    std::uint32_t ref = kNone32;
                    double best = 1e300;
                    for (int q = static_cast<int>(jn); ref == kNone32 && q >= 0; q = joint_parent_.empty() ? -1 : joint_parent_[static_cast<std::size_t>(q)])
                        for (const auto ci : comp_clusters[component_of_[v]]) {
                            const auto& c = bone_clusters_[ci];
                            if (static_cast<int>(c.joint) != q) continue;
                            const double d = length_squared(c.rest_com - rest);
                            if (d < best) { best = d; ref = ci; }
                        }
                    if (ref == kNone32) { g = -2; break; }
                    slot_ref[v][static_cast<std::size_t>(k)] = ref;
                    const std::int64_t eg = find(ref);
                    g = g == -3 ? eg : (g == eg ? g : -2);
                }
                group[v] = g == -3 ? -2 : g;
                continue;
            }
            std::int64_t g = -3;
            for (int k = 0; k < 4; ++k) {
                const std::int32_t e = skin_src_[v][k];
                if (e < 0) continue;
                const EffEntry& en = eff_[static_cast<std::size_t>(e)];
                const std::int64_t eg = en.soft ? static_cast<std::int64_t>(bone_clusters_.size()) + en.ref : find(en.ref);
                slot_ref[v][static_cast<std::size_t>(k)] = en.soft ? kNone32 : en.ref;
                g = g == -3 ? eg : (g == eg ? g : -2);
            }
            group[v] = g == -3 ? -2 : g;
        }
        bond_lattice_.assign(bond_a_.size(), 0u);
        for (std::size_t b = 0; b < bond_a_.size(); ++b) {
            if (!bond_active_[b]) continue;
            const std::uint32_t va = bond_a_[b], vb = bond_b_[b];
            if (rig_enabled_[va] && rig_enabled_[vb]) continue;  // both follow the rig pose
            bool lattice = group[va] != group[vb] || group[va] == -2;
            for (int ka = 0; ka < 4 && !lattice; ++ka)
                for (int kb = 0; kb < 4 && !lattice; ++kb)
                    if (slot_ref[va][static_cast<std::size_t>(ka)] != kNone32 && slot_ref[vb][static_cast<std::size_t>(kb)] != kNone32 && joints_[va][ka] == joints_[vb][kb]
                        && slot_ref[va][static_cast<std::size_t>(ka)] != slot_ref[vb][static_cast<std::size_t>(kb)])
                        lattice = true;  // two fragments of the same bone
            bond_lattice_[b] = lattice ? 1u : 0u;
        }
    }

    // Segments: each fragment with the released tissue that follows it.
    for (auto& c : bone_clusters_) {
        c.followers.clear();
        c.seg_rest_com = c.rest_com;
        c.seg_inv_mass = c.inv_mass;
        c.seg_inv_inertia_rest = c.inv_inertia_rest;
    }
    for (std::uint32_t v = 0; v < n; ++v) {
        if (!alive_[v] || rig_enabled_[v] || tissue_[v] == Tissue::Bone || tissue_[v] == Tissue::Marrow) continue;
        for (int k = 0; k < 4; ++k) {
            const std::int32_t e = skin_src_[v][k];
            if (e < 0 || eff_[static_cast<std::size_t>(e)].soft) continue;
            bone_clusters_[eff_[static_cast<std::size_t>(e)].ref].followers.push_back({v, weights_[v][k]});
        }
    }
    for (auto& c : bone_clusters_) {
        if (c.followers.empty() || c.voxels.empty()) continue;
        double mass = 0.0;
        Vec3 mc{};
        auto add_mass = [&](std::uint32_t v, double w) {
            const double m = w / voxel_inv_mass_[v];
            mass += m;
            mc += voxel_rest_center(v) * m;
        };
        for (const auto v : c.voxels) add_mass(v, 1.0);
        for (const auto& f : c.followers) add_mass(f.first, f.second);
        if (!(mass > 0.0)) continue;
        c.seg_rest_com = mc / mass;
        c.seg_inv_mass = 1.0 / mass;
        M3 I{};
        auto add_inertia = [&](std::uint32_t v, double w) {
            const double m = w / voxel_inv_mass_[v];
            const Vec3 o = voxel_rest_center(v) - c.seg_rest_com;
            const double self = m * h_ * h_ / 6.0, d2 = dot(o, o);
            I[0] += m * (d2 - o.x * o.x) + self; I[4] += m * (d2 - o.y * o.y) + self; I[8] += m * (d2 - o.z * o.z) + self;
            I[1] -= m * o.x * o.y; I[3] -= m * o.x * o.y;
            I[2] -= m * o.x * o.z; I[6] -= m * o.x * o.z;
            I[5] -= m * o.y * o.z; I[7] -= m * o.y * o.z;
        };
        for (const auto v : c.voxels) add_inertia(v, 1.0);
        for (const auto& f : c.followers) add_inertia(f.first, f.second);
        M3 inv;
        if (invert(I, inv)) c.seg_inv_inertia_rest = inv;
    }
}

void AnatomyBody::update_skin_frames() {
    if (skin_sources_dirty_ || topology_dirty_ || bone_clusters_dirty_) rebuild_skin_sources();
    if (config_bone_rigidity_off_) solve_bone_clusters(0.0f);  // frames only
    for (auto& s : soft_frames_) {
        if (s.voxels.size() < 2) continue;
        bool awake = false;
        for (const auto v : s.voxels) awake |= kinematic_[v] == 0;
        if (!awake) continue;
        Vec3 com{};
        for (const auto v : s.voxels) com += voxel_center(v);
        com = com / static_cast<double>(s.voxels.size());
        M3 A{};
        for (const auto v : s.voxels) {
            const Vec3 p = voxel_center(v) - com;
            const Vec3 r = Vec3{soft_ref_x_[v], soft_ref_y_[v], soft_ref_z_[v]} - s.ref_com;
            A[0] += p.x * r.x; A[1] += p.y * r.x; A[2] += p.z * r.x;
            A[3] += p.x * r.y; A[4] += p.y * r.y; A[5] += p.z * r.y;
            A[6] += p.x * r.z; A[7] += p.y * r.z; A[8] += p.z * r.z;
        }
        extract_rotation(A, s.q, 20);
        s.X.m = quat_to_matrix(s.q);
        s.X.t = com - mul(s.X.m, s.ref_com);
    }
    for (auto& e : eff_) {
        const JointTransform x = e.soft ? soft_frames_[e.ref].X : cluster_transform(bone_clusters_[e.ref]);
        e.E = compose(x, e.rel);
    }
    for (const std::uint32_t v : dyn_voxels_) {
        if (!rig_enabled_[v]) {
            const Vec3 rest{rest_cx_[v], rest_cy_[v], rest_cz_[v]};
            Vec3 t{};
            std::array<float, 9> m{};
            bool any = false;
            for (int k = 0; k < 4; ++k) {
                const std::int32_t e = skin_src_[v][k];
                if (e < 0) continue;
                any = true;
                const JointTransform& E = eff_[static_cast<std::size_t>(e)].E;
                const double w = weights_[v][k];
                t += E.apply(rest) * w;
                for (int i = 0; i < 9; ++i) m[static_cast<std::size_t>(i)] += static_cast<float>(E.m[static_cast<std::size_t>(i)] * w);
            }
            if (!any) continue;  // unbound voxel: keeps its last placement
            target_m_[v] = m;
            target_x_[v] = static_cast<float>(t.x);
            target_y_[v] = static_cast<float>(t.y);
            target_z_[v] = static_cast<float>(t.z);
        }
        skin_f_[v] = orthonormal(target_m_[v]);
    }
}

double AnatomyBody::bone_shape_error() const {
    // Rigid-motion invariant: change of every voxel's distance to two
    // reference voxels of its fragment (first and last) against the rest lattice.
    double worst = 0.0;
    for (const auto& c : bone_clusters_) {
        if (c.voxels.size() < 2 || c.kinematic) continue;
        const std::size_t refs[2] = {0, c.voxels.size() - 1};
        for (const std::size_t ref : refs) {
            const Vec3 x0 = voxel_center(c.voxels[ref]);
            for (std::size_t i = 0; i < c.voxels.size(); ++i)
                worst = std::max(worst, std::abs(length(voxel_center(c.voxels[i]) - x0) - length(c.rest_offsets[i] - c.rest_offsets[ref])));
        }
    }
    return worst;
}

double AnatomyBody::bone_joint_gap() const {
    double worst = 0.0;
    for (const auto& j : bone_joints_) {
        const BoneCluster& A = bone_clusters_[j.a];
        const BoneCluster& B = bone_clusters_[j.b];
        if (A.kinematic && B.kinematic) continue;
        const Vec3 gap = (B.com + mul(B.R, j.rest_anchor - B.rest_com)) - (A.com + mul(A.R, j.rest_anchor - A.rest_com));
        worst = std::max(worst, length(gap - mul(A.R, j.bias)));
    }
    return worst;
}

std::vector<AnatomyBody::SkeletonLink> AnatomyBody::skeleton_links() {
    if (topology_dirty_) rebuild_components();
    if (bone_clusters_dirty_) rebuild_bone_clusters();
    std::vector<SkeletonLink> out;
    out.reserve(bone_joints_.size());
    for (const auto& j : bone_joints_) {
        BoneCluster a = bone_clusters_[j.a], b = bone_clusters_[j.b];
        if (!a.warm) seed_cluster_frame(a);
        if (!b.warm) seed_cluster_frame(b);
        out.push_back({a.com, a.com + mul(a.R, j.rest_anchor - a.rest_com), b.com + mul(b.R, j.rest_anchor - b.rest_com), b.com, j.pivot});
    }
    return out;
}

bool AnatomyBody::physical_joint_transform(std::uint16_t j, JointTransform& out) {
    if (topology_dirty_) rebuild_components();
    if (bone_clusters_dirty_) rebuild_bone_clusters();
    // Root island: the component holding the largest root-joint fragment.
    std::uint32_t root_comp = kNone32;
    std::size_t root_size = 0;
    for (const auto& c : bone_clusters_) {
        if (c.voxels.empty() || std::find(root_joints_.begin(), root_joints_.end(), c.joint) == root_joints_.end()) continue;
        if (c.voxels.size() > root_size) {
            root_size = c.voxels.size();
            root_comp = component_of_[c.voxels.front()];
        }
    }
    const BoneCluster* best = nullptr;
    for (auto& c : bone_clusters_) {
        if (c.voxels.empty() || c.joint != j || component_of_[c.voxels.front()] != root_comp) continue;
        if (!best || c.voxels.size() > best->voxels.size()) best = &c;
    }
    if (!best) return false;
    BoneCluster frame = *best;
    if (!frame.warm) seed_cluster_frame(frame);
    out = cluster_transform(frame);
    return true;
}


void AnatomyBody::debug_bond_stats(std::FILE* out) const {
    std::size_t nl = 0, np = 0, nlc = 0; double sl = 0, sp = 0, ml = 0, mp = 0; double shear = 0;
    for (std::size_t bi = 0; bi < bond_a_.size(); ++bi) {
        if (!bond_active_[bi]) continue;
        const std::uint32_t va = bond_a_[bi], vb = bond_b_[bi];
        const int axis = bond_axis_[bi]; const int bit = 1 << axis;
        const bool lat = bond_lattice_[bi] != 0;
        const auto& Fa = kinematic_[va] == 1 ? target_m_[va] : skin_f_[va];
        const auto& Fb = kinematic_[vb] == 1 ? target_m_[vb] : skin_f_[vb];
        double worst = 0;
        for (int c = 0; c < 8; ++c) {
            if (!(c & bit)) continue;
            const int cb = c & ~bit; const float r = r_;
            const float ax = (c & 1) ? r : -r, ay = (c & 2) ? r : -r, az = (c & 4) ? r : -r;
            const float bx = (cb & 1) ? r : -r, by = (cb & 2) ? r : -r, bz = (cb & 4) ? r : -r;
            float gx = 0, gy = 0, gz = 0;
            if (!lat) {
                gx = target_x_[vb] - target_x_[va] + (Fb[0] * bx + Fb[3] * by + Fb[6] * bz) - (Fa[0] * ax + Fa[3] * ay + Fa[6] * az);
                gy = target_y_[vb] - target_y_[va] + (Fb[1] * bx + Fb[4] * by + Fb[7] * bz) - (Fa[1] * ax + Fa[4] * ay + Fa[7] * az);
                gz = target_z_[vb] - target_z_[va] + (Fb[2] * bx + Fb[5] * by + Fb[8] * bz) - (Fa[2] * ax + Fa[5] * ay + Fa[8] * az);
            }
            const std::size_t pa = std::size_t(va) * 8 + c, pb = std::size_t(vb) * 8 + cb;
            const double dx = px_[pb] - px_[pa] - gx, dy = py_[pb] - py_[pa] - gy, dz = pz_[pb] - pz_[pa] - gz;
            worst = std::max(worst, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        if (lat) { ++nl; sl += worst; ml = std::max(ml, worst); if (worst > 0.25 * 2 * r_) ++nlc; }
        else { ++np; sp += worst; mp = std::max(mp, worst); }
    }
    {
        std::map<std::pair<int,int>, int> hist;
        for (std::size_t bi = 0; bi < bond_a_.size(); ++bi) {
            if (!bond_active_[bi] || !bond_lattice_[bi]) continue;
            int ja = joints_[bond_a_[bi]][0], jb = joints_[bond_b_[bi]][0];
            if (ja > jb) std::swap(ja, jb);
            ++hist[{ja, jb}];
        }
        for (const auto& [k, c] : hist) if (c >= 20) std::fprintf(out, "  lattice %d-%d: %d\n", k.first, k.second, c);
        std::fprintf(out, "  fragments:");
        for (const auto& c : bone_clusters_) std::fprintf(out, " j%d(%zu,f%zu%s)", int(c.joint), c.voxels.size(), c.followers.size(), c.kinematic ? ",kin" : "");
        std::fprintf(out, "\n  joints:");
        for (const auto& j : bone_joints_) std::fprintf(out, " %d-%d%s", int(bone_clusters_[j.a].joint), int(bone_clusters_[j.b].joint), j.pivot ? "" : "c");
        std::fprintf(out, "\n  limit excess:");
        for (const auto& j : bone_joints_) {
            if (!j.pivot || j.child == kNoJoint) continue;
            const double e = length(limit_excess(j));
            const BoneCluster& P = bone_clusters_[j.flip ? j.b : j.a];
            const BoneCluster& C = bone_clusters_[j.flip ? j.a : j.b];
            const M3 rel = matmul(transpose(P.R), C.R);
            const double ang = std::acos(std::clamp((rel[0] + rel[4] + rel[8] - 1.0) * 0.5, -1.0, 1.0));
            if (e > 1e-3 || ang > 0.8) std::fprintf(out, " %s(ang %.2f, excess %.3f)", joint_names_[j.child].c_str(), ang, e);
        }
        std::fprintf(out, "\n  soft frames %zu\n", soft_frames_.size());
    }
    {
        std::map<int, std::pair<double,int>> low;
        for (std::uint32_t v = 0; v < tissue_.size(); ++v) {
            if (!alive_[v]) continue;
            double lo = 1e9;
            for (std::size_t p = std::size_t(v) * 8; p < std::size_t(v) * 8 + 8; ++p) lo = std::min(lo, double(py_[p]));
            if (lo < ground_height_ - 1e-4) { auto& e = low[joints_[v][0]]; e.first = std::min(e.first, lo - ground_height_); ++e.second; }
        }
        for (auto& [j, e] : low) std::fprintf(out, "  below ground joint %d: %d voxels, deepest %.4f\n", j, e.second, e.first);
    }
    double maxdev = 0;
    for (std::size_t v = 0; v < target_m_.size(); ++v) {
        const auto& F = target_m_[v];
        for (int c = 0; c < 3; ++c) {
            const double n = std::sqrt(double(F[c*3])*F[c*3] + double(F[c*3+1])*F[c*3+1] + double(F[c*3+2])*F[c*3+2]);
            maxdev = std::max(maxdev, std::fabs(n - 1.0));
        }
        shear = std::max(shear, std::fabs(double(F[0])*F[3] + double(F[1])*F[4] + double(F[2])*F[5]));
    }
    std::fprintf(out, "bondstats lattice n=%zu mean=%.4f max=%.4f over0.25h=%zu | posed n=%zu mean=%.5f max=%.5f | target_m scale dev=%.3f shear=%.3f h=%.4f\n",
                 nl, nl ? sl / nl : 0.0, ml, nlc, np, np ? sp / np : 0.0, mp, maxdev, shear, 2 * r_);
}

} // namespace sarx
