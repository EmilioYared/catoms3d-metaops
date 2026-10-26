/*! @file structuralModel.h
 *  @brief Pure statics core for the "will this action break the structure?" utility.
 *
 *  This is a self-contained linear truss finite-element solver (Eigen only, no VisibleSim
 *  types) so it can be unit-tested in isolation. It is the SAME model that was cross-validated
 *  to 1e-6 against an independent oracle in the ReactiveBuild replication
 *  (reactivebuild/cpp/include/reactivebuild/catom3d_fem.hpp): each module is a rigid 4-node
 *  tetrahedron and each bond between two adjacent modules is a 16-bar bipartite bundle. The
 *  bundle transmits force AND moment, so a thin cantilever/chain is solvable (a single
 *  node/bond per module would be a pin-jointed mechanism = singular).
 *
 *  structuralIntegrity.h wraps this with the lattice (turns a set of occupied cells into
 *  centres + bonds) and the connectivity/ground checks. Keep this file free of VisibleSim
 *  headers so the standalone test (utils/test_structuralModel.cpp) can compile it alone.
 */
#ifndef STRUCTURAL_MODEL_H_
#define STRUCTURAL_MODEL_H_

#include "../deps/Eigen/Dense"
#include "../deps/Eigen/Sparse"

#include <array>
#include <cmath>
#include <vector>

namespace BaseSimulator {
namespace structural {

using Vec3 = Eigen::Vector3d;

/// Physical parameters of the truss model. Only the ratio (load : limit) affects the verdict,
/// so the defaults are the Catoms3D scene values (weight 1 per module, bond limits 15 / 10).
struct ModelParams {
    double moduleWeight = 1.0;   //!< per-module weight (same units as the limits)
    double tensileLimit = 15.0;  //!< bond pull-apart limit
    double shearLimit   = 10.0;  //!< bond shear limit
    double tetraRadius  = 0.25;  //!< module half-size in world units -> the bond moment lever arm
    double kModule = 5e10;       //!< near-rigid intra-module bar stiffness (EA)
    double kBond   = 1e10;       //!< bond bar stiffness (EA)
    double tol     = 1e-6;
};

/// Force carried by one bond (net over its 16 bars), and its utilisation vs the limits.
struct BondForce {
    int a = 0, b = 0;        //!< the two module indices
    double axial = 0;        //!< + tension (pull apart), - compression, along the bond
    double shear = 0;
    double bending = 0;
    double utilTension = 0;  //!< max(axial,0)/tensileLimit  ( >= 1 => the bond breaks )
    double utilShear = 0;    //!< shear/shearLimit
};

/// Result of solving one structure snapshot.
struct SolveResult {
    bool solved = false;                 //!< false => under-constrained / mechanism (would collapse)
    std::vector<BondForce> bonds;
    double maxUtilTension = 0, maxUtilShear = 0;
    int worstBond = -1;                  //!< index into bonds of the highest tensile utilisation
    Vec3 reactionSum = Vec3::Zero();     //!< sum of support reactions (== +totalWeight when solved)
    double totalWeight = 0;
};

/// Body-frame node offsets of a 4-node regular tetrahedron of the given circumradius.
inline std::array<Vec3, 4> tetraOffsets(double r) {
    static const double v[4][3] = {{1, 1, 1}, {1, -1, -1}, {-1, 1, -1}, {-1, -1, 1}};
    const double s = r / std::sqrt(3.0);
    std::array<Vec3, 4> o;
    for (int i = 0; i < 4; ++i) o[i] = Vec3(v[i][0] * s, v[i][1] * s, v[i][2] * s);
    return o;
}

/// Solve the tetra+bundle truss under gravity (-z).
///  centers[i] : world position of module i.
///  bonds      : adjacent module index pairs {i,j} (each once).
///  fixed[i]   : true => module i is pinned to the ground.
/// Returns per-bond resultants + a static-equilibrium check. On a singular system (a floating
/// or under-supported structure) it returns solved=false rather than throwing -- that is itself
/// the "it would collapse" verdict.
inline SolveResult solveTruss(const std::vector<Vec3>& centers,
                              const std::vector<std::array<int, 2>>& bonds,
                              const std::vector<char>& fixed,
                              const ModelParams& P = ModelParams()) {
    SolveResult R;
    const int nMod = static_cast<int>(centers.size());
    R.totalWeight = nMod * P.moduleWeight;
    if (nMod == 0) { R.solved = true; return R; }

    const int N = 4 * nMod;
    auto tet = tetraOffsets(P.tetraRadius);
    std::vector<Vec3> node(N);
    for (int m = 0; m < nMod; ++m)
        for (int k = 0; k < 4; ++k) node[4 * m + k] = centers[m] + tet[k];

    struct Elem { int i, j; double k; };
    std::vector<Elem> el;
    el.reserve(6 * nMod + 16 * bonds.size());
    static const int te[6][2] = {{0, 1}, {0, 2}, {0, 3}, {1, 2}, {1, 3}, {2, 3}};
    for (int m = 0; m < nMod; ++m)
        for (auto& e : te) el.push_back({4 * m + e[0], 4 * m + e[1], P.kModule});
    const int bondBase = static_cast<int>(el.size());  // == 6*nMod
    for (const auto& b : bonds)
        for (int a = 0; a < 4; ++a)
            for (int c = 0; c < 4; ++c) el.push_back({4 * b[0] + a, 4 * b[1] + c, P.kBond});

    const int M = static_cast<int>(el.size());
    const int ndof = 3 * N;

    std::vector<Eigen::Triplet<double>> trips;
    trips.reserve(static_cast<size_t>(M) * 36);
    std::vector<Vec3> axis(M);
    std::vector<double> kv(M, 0.0);
    for (int m = 0; m < M; ++m) {
        Vec3 d = node[el[m].j] - node[el[m].i];
        double len = d.norm();
        if (len < 1e-12) { axis[m] = Vec3(0, 0, 1); continue; }  // degenerate: no stiffness
        Vec3 c = d / len;
        double k = el[m].k / len;
        kv[m] = k;
        axis[m] = c;
        Eigen::Matrix3d B = k * (c * c.transpose());
        int di = 3 * el[m].i, dj = 3 * el[m].j;
        for (int a = 0; a < 3; ++a)
            for (int bb = 0; bb < 3; ++bb) {
                double val = B(a, bb);
                trips.emplace_back(di + a, di + bb, val);
                trips.emplace_back(di + a, dj + bb, -val);
                trips.emplace_back(dj + a, di + bb, -val);
                trips.emplace_back(dj + a, dj + bb, val);
            }
    }
    Eigen::SparseMatrix<double> K(ndof, ndof);
    K.setFromTriplets(trips.begin(), trips.end());

    Eigen::VectorXd f = Eigen::VectorXd::Zero(ndof);
    for (int m = 0; m < nMod; ++m)
        for (int k = 0; k < 4; ++k) f(3 * (4 * m + k) + 2) -= 0.25 * P.moduleWeight;  // gravity -z

    std::vector<int> freeD;
    freeD.reserve(ndof);
    for (int m = 0; m < nMod; ++m) {
        bool fx = (m < static_cast<int>(fixed.size()) && fixed[m]);
        if (fx) continue;
        for (int k = 0; k < 4; ++k)
            for (int a = 0; a < 3; ++a) freeD.push_back(3 * (4 * m + k) + a);
    }
    const int nf = static_cast<int>(freeD.size());

    Eigen::VectorXd u = Eigen::VectorXd::Zero(ndof);
    if (nf > 0) {
        Eigen::SparseMatrix<double> Pp(nf, ndof);
        std::vector<Eigen::Triplet<double>> pt;
        pt.reserve(nf);
        for (int r = 0; r < nf; ++r) pt.emplace_back(r, freeD[r], 1.0);
        Pp.setFromTriplets(pt.begin(), pt.end());

        Eigen::SparseMatrix<double> Kff = Pp * K * Pp.transpose();
        Kff.makeCompressed();
        Eigen::VectorXd ff = Pp * f;

        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.compute(Kff);
        if (solver.info() != Eigen::Success) return R;  // singular -> solved stays false
        Eigen::VectorXd uf = solver.solve(ff);
        if (solver.info() != Eigen::Success || !uf.allFinite()) return R;
        u = Pp.transpose() * uf;
    }
    R.solved = true;

    Eigen::VectorXd axf(M);
    for (int m = 0; m < M; ++m) {
        int i = el[m].i, j = el[m].j;
        Vec3 du(u(3 * j) - u(3 * i), u(3 * j + 1) - u(3 * i + 1), u(3 * j + 2) - u(3 * i + 2));
        axf(m) = kv[m] * du.dot(axis[m]);
    }
    Eigen::VectorXd Rr = K * u - f;

    for (size_t bi = 0; bi < bonds.size(); ++bi) {
        int A = 4 * bonds[bi][0], Bn = 4 * bonds[bi][1];
        Vec3 ca = Vec3::Zero(), cb = Vec3::Zero();
        for (int k = 0; k < 4; ++k) { ca += node[A + k]; cb += node[Bn + k]; }
        ca /= 4.0; cb /= 4.0;
        Vec3 ax = cb - ca;
        double na = ax.norm();
        Vec3 axh = na > 0 ? (ax / na) : Vec3(0, 0, 1);
        Vec3 ref = 0.5 * (ca + cb);
        Vec3 F = Vec3::Zero(), Mm = Vec3::Zero();
        for (int e = 0; e < 16; ++e) {
            int m = bondBase + 16 * static_cast<int>(bi) + e;
            int i = el[m].i, j = el[m].j;  // i in A-group, j in B-group by construction
            double Nf = axf(m);
            Vec3 pa = node[i], pb = node[j];
            Vec3 cdir = (pb - pa).normalized();
            Vec3 fOnB = -Nf * cdir;  // tension pulls b toward a
            F += fOnB;
            Mm += (pb - ref).cross(fOnB);
        }
        double axial = F.dot(axh);
        double shear = (F - axial * axh).norm();
        double tor = Mm.dot(axh);
        double bending = (Mm - tor * axh).norm();
        BondForce bf;
        bf.a = bonds[bi][0];
        bf.b = bonds[bi][1];
        bf.axial = axial;
        bf.shear = shear;
        bf.bending = bending;
        bf.utilTension = std::max(axial, 0.0) / P.tensileLimit;
        bf.utilShear = shear / P.shearLimit;
        if (bf.utilTension > R.maxUtilTension) { R.maxUtilTension = bf.utilTension; R.worstBond = static_cast<int>(bi); }
        if (bf.utilShear > R.maxUtilShear) R.maxUtilShear = bf.utilShear;
        R.bonds.push_back(bf);
    }

    for (int m = 0; m < nMod; ++m)
        if (m < static_cast<int>(fixed.size()) && fixed[m])
            for (int k = 0; k < 4; ++k)
                R.reactionSum += Vec3(Rr(3 * (4 * m + k)), Rr(3 * (4 * m + k) + 1), Rr(3 * (4 * m + k) + 2));
    return R;
}

}  // namespace structural
}  // namespace BaseSimulator

#endif  // STRUCTURAL_MODEL_H_
