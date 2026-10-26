/*! @file structuralIntegrity.h
 *  @brief "Will this action break the structure?" for lattice modular robots (Catoms3D & co).
 *
 *  A reusable decision function an algorithm/BlockCode calls BEFORE committing a motion, to ask:
 *  if I move / remove this module, will the assembly break? It compares the start and end
 *  configurations and returns whether the action makes the structure "bad".
 *
 *  A structure is considered BROKEN if any of these hold (each toggleable in Params):
 *    - DISCONNECTED : it splits into more than one piece (a part falls off);
 *    - UNGROUNDED   : some part is no longer path-connected to the ground layer (a floating island);
 *    - OVERLOADED / MECHANISM : the linear truss statics are singular (a part would collapse), or
 *                     a bond exceeds its tensile/shear limit under gravity. Uses the SAME truss-FEM
 *                     (structuralModel.h) cross-validated to 1e-6 in the ReactiveBuild replication;
 *    - TIP-OVER     : the centre of mass leaves the support footprint (reported; off by default).
 *
 *  Usage from a Catoms3DBlockCode (it has a cached `lattice` pointer):
 *      using namespace BaseSimulator::structural;
 *      if (wouldMoveBreak(*lattice, module->position, targetCell))
 *          ; // don't do this move -- it would break the structure
 *
 *  Templated on the lattice type so this header stays light (no lattice.h / GUI includes) and
 *  unit-testable with a fake lattice. `LatticeT` only needs these const methods:
 *      std::vector<Cell3DPosition> getRelativeConnectivity(const Cell3DPosition&) const;
 *      Vector3D                    gridToWorldPosition(const Cell3DPosition&) const;
 *      Cell3DPosition              getGridLowerBounds(int z) const;   // z=-1 for whole grid
 *      Cell3DPosition              getGridUpperBounds(int z = -1) const;
 *      bool                        cellHasBlock(const Cell3DPosition&) const;
 *  VisibleSim's Lattice provides all of these, so `wouldMoveBreak(*lattice, ...)` just works.
 */
#ifndef STRUCTURAL_INTEGRITY_H_
#define STRUCTURAL_INTEGRITY_H_

#include "structuralModel.h"
#include "../math/cell3DPosition.h"
#include "../math/vector3D.h"

#include <algorithm>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace BaseSimulator {
namespace structural {

/// Tunables for the structural verdict. Defaults match the Catoms3D scene (unit module weight,
/// bond limits 15 / 10). Only the weight:limit ratio changes the overload verdict.
struct Params {
    double moduleWeight = 1.0;
    double tensileLimit = 15.0;
    double shearLimit = 10.0;
    double tetraFraction = 0.25;  //!< tetra radius = tetraFraction * nearest-neighbour spacing
    double kModule = 5e10, kBond = 1e10;
    double comMargin = 0.5;       //!< tip-over slack, in lattice-cell world units
    bool checkConnected = true;
    bool checkGrounded = true;
    bool checkOverload = true;    //!< the validated FEM (mechanism + bond limits)
    bool checkTipOver = false;
};

/// Full report for one configuration.
struct Verdict {
    int nModules = 0;
    int nComponents = 0;
    bool connected = true;    //!< a single connected component
    bool grounded = true;     //!< every module reaches the ground layer through the structure
    bool solvable = true;     //!< truss statics solved (not a mechanism)
    bool withinLimits = true; //!< no bond over its tensile/shear limit
    bool comSupported = true; //!< centre of mass over the base footprint
    double maxBondUtil = 0.0; //!< worst bond load / limit ( >= 1 => a bond snaps )
    bool broken = false;      //!< overall verdict per the enabled checks

    std::string reason() const {
        if (!broken) return "ok";
        std::ostringstream ss;
        const char* sep = "";
        if (!connected)    { ss << sep << "disconnected(" << nComponents << " pieces)"; sep = ", "; }
        if (!grounded)     { ss << sep << "ungrounded (floating part)"; sep = ", "; }
        if (!solvable)     { ss << sep << "unstable (mechanism/collapse)"; sep = ", "; }
        if (!withinLimits) { ss << sep << "overloaded (bond util " << maxBondUtil << ")"; sep = ", "; }
        if (!comSupported) { ss << sep << "tips over (COM outside base)"; sep = ", "; }
        return ss.str();
    }
};

/// Analyse an explicit set of occupied cells against the given lattice.
template <class LatticeT>
Verdict analyze(const std::set<Cell3DPosition>& cells, const LatticeT& lat,
                const Params& p = Params()) {
    Verdict v;
    v.nModules = (int)cells.size();
    if (cells.empty()) return v;  // empty structure: trivially fine

    std::vector<Cell3DPosition> idx(cells.begin(), cells.end());
    std::map<Cell3DPosition, int> id;
    for (int i = 0; i < (int)idx.size(); ++i) id[idx[i]] = i;

    // adjacency within the set, using the lattice's own (parity-aware) connectivity
    std::vector<std::vector<int>> adj(idx.size());
    std::vector<std::array<int, 2>> bonds;
    for (int i = 0; i < (int)idx.size(); ++i)
        for (const Cell3DPosition& rel : lat.getRelativeConnectivity(idx[i])) {
            Cell3DPosition nb = idx[i] + rel;
            auto it = id.find(nb);
            if (it != id.end()) {
                adj[i].push_back(it->second);
                if (it->second > i) bonds.push_back({i, it->second});
            }
        }

    // connected components (BFS)
    std::vector<int> comp(idx.size(), -1);
    int nc = 0;
    for (int s = 0; s < (int)idx.size(); ++s) {
        if (comp[s] != -1) continue;
        ++nc;
        std::queue<int> q; q.push(s); comp[s] = nc;
        while (!q.empty()) { int u = q.front(); q.pop();
            for (int w : adj[u]) if (comp[w] == -1) { comp[w] = nc; q.push(w); } }
    }
    v.nComponents = nc;
    v.connected = (nc == 1);

    // ground layer = the lowest occupied z; those modules are pinned to the floor.
    short minz = idx[0][2];
    for (const auto& c : idx) minz = std::min<short>(minz, c[2]);
    std::vector<char> fixed(idx.size(), 0);
    for (int i = 0; i < (int)idx.size(); ++i) fixed[i] = (idx[i][2] == minz) ? 1 : 0;

    // grounded: every module reachable from the ground layer through the structure
    {
        std::vector<char> seen(idx.size(), 0);
        std::queue<int> q;
        int reached = 0;
        for (int i = 0; i < (int)idx.size(); ++i) if (fixed[i]) { seen[i] = 1; ++reached; q.push(i); }
        while (!q.empty()) { int u = q.front(); q.pop();
            for (int w : adj[u]) if (!seen[w]) { seen[w] = 1; ++reached; q.push(w); } }
        v.grounded = (reached == v.nModules);
    }

    // world-space centres for the statics
    std::vector<Vec3> centers(idx.size());
    for (int i = 0; i < (int)idx.size(); ++i) {
        Vector3D w = lat.gridToWorldPosition(idx[i]);
        centers[i] = Vec3(w[0], w[1], w[2]);
    }

    ModelParams mp;
    mp.moduleWeight = p.moduleWeight;
    mp.tensileLimit = p.tensileLimit;
    mp.shearLimit = p.shearLimit;
    mp.kModule = p.kModule;
    mp.kBond = p.kBond;
    double spacing = 1.0;
    if (!bonds.empty()) spacing = (centers[bonds[0][0]] - centers[bonds[0][1]]).norm();
    if (spacing < 1e-9) spacing = 1.0;
    mp.tetraRadius = p.tetraFraction * spacing;

    SolveResult sr = solveTruss(centers, bonds, fixed, mp);
    v.solvable = sr.solved;
    v.maxBondUtil = std::max(sr.maxUtilTension, sr.maxUtilShear);
    v.withinLimits = sr.solved && v.maxBondUtil < 1.0;

    // centre of mass over the base footprint (xy of the ground layer)
    {
        double cx = 0, cy = 0;
        for (const auto& c : centers) { cx += c.x(); cy += c.y(); }
        cx /= centers.size(); cy /= centers.size();
        double xlo = 1e300, xhi = -1e300, ylo = 1e300, yhi = -1e300;
        for (int i = 0; i < (int)idx.size(); ++i) if (fixed[i]) {
            xlo = std::min(xlo, centers[i].x()); xhi = std::max(xhi, centers[i].x());
            ylo = std::min(ylo, centers[i].y()); yhi = std::max(yhi, centers[i].y());
        }
        v.comSupported = (cx >= xlo - p.comMargin && cx <= xhi + p.comMargin &&
                          cy >= ylo - p.comMargin && cy <= yhi + p.comMargin);
    }

    v.broken = (p.checkConnected && !v.connected) ||
               (p.checkGrounded && !v.grounded) ||
               (p.checkOverload && (!v.solvable || !v.withinLimits)) ||
               (p.checkTipOver && !v.comSupported);
    return v;
}

/// Collect every occupied cell currently on the lattice (scans the grid bounds).
template <class LatticeT>
std::set<Cell3DPosition> collectCells(const LatticeT& lat) {
    std::set<Cell3DPosition> s;
    const Cell3DPosition upper = lat.getGridUpperBounds();
    for (int z = 0; z <= upper[2]; ++z) {
        Cell3DPosition lo = lat.getGridLowerBounds(z);
        Cell3DPosition hi = lat.getGridUpperBounds(z);
        for (int y = lo[1]; y <= hi[1]; ++y)
            for (int x = lo[0]; x <= hi[0]; ++x) {
                Cell3DPosition p((short)x, (short)y, (short)z);
                if (lat.cellHasBlock(p)) s.insert(p);
            }
    }
    return s;
}

/// Analyse the current live assembly.
template <class LatticeT>
Verdict analyzeCurrent(const LatticeT& lat, const Params& p = Params()) {
    return analyze(collectCells(lat), lat, p);
}

/// Compare two configurations: returns true iff `end` is broken in a way `start` was not, i.e.
/// the action introduced the breakage (a pre-existing problem is not blamed on this action).
template <class LatticeT>
bool wouldBreak(const std::set<Cell3DPosition>& start, const std::set<Cell3DPosition>& end,
                const LatticeT& lat, const Params& p = Params()) {
    Verdict a = analyze(start, lat, p);
    Verdict b = analyze(end, lat, p);
    return b.broken && !a.broken;
}

/// Would moving the module at `from` to `to` (in the current assembly) break the structure?
template <class LatticeT>
bool wouldMoveBreak(const LatticeT& lat, const Cell3DPosition& from, const Cell3DPosition& to,
                    const Params& p = Params()) {
    std::set<Cell3DPosition> start = collectCells(lat);
    std::set<Cell3DPosition> end = start;
    end.erase(from);
    end.insert(to);
    return wouldBreak(start, end, lat, p);
}

/// Would removing the module at `cell` (e.g. detaching it) break the structure?
template <class LatticeT>
bool wouldRemoveBreak(const LatticeT& lat, const Cell3DPosition& cell,
                      const Params& p = Params()) {
    std::set<Cell3DPosition> start = collectCells(lat);
    std::set<Cell3DPosition> end = start;
    end.erase(cell);
    return wouldBreak(start, end, lat, p);
}

}  // namespace structural
}  // namespace BaseSimulator

#endif  // STRUCTURAL_INTEGRITY_H_
