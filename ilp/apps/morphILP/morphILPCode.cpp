#include "morphILPCode.h"

#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <algorithm>

using namespace std;

namespace {

/// steps[k] = the moves the planner scheduled for step k
vector<vector<PlannedMove>> g_steps;
/// which moves have actually been carried out (a move whose module was still mid-rotation when
/// its step fired is simply picked up on a later tick, so no planned move is ever dropped)
vector<vector<char>> g_done;
/// whether a refusal has already been reported for that move (refusals may be transient)
vector<vector<char>> g_warned;
bool g_loaded = false;
int g_rotations = 0, g_refused = 0;

/// extra ticks after the last planned step, so late moves can still catch up
const int GRACE_TICKS = 12;

/// microseconds between planned steps -- must exceed a rotation's duration so each step
/// finishes before the next one starts. Override with MORPH_PERIOD.
Time stepPeriod() {
    const char *e = getenv("MORPH_PERIOD");
    return e ? (Time)atoll(e) : (Time)5000000;
}

/// Load "step,fx,fy,fz,tx,ty,tz". Path from MORPH_PLAN, else morph_plan.csv beside the binary.
void loadPlan() {
    if (g_loaded) return;
    g_loaded = true;
    const char *env = getenv("MORPH_PLAN");
    string path = env ? env : "morph_plan.csv";
    ifstream f(path);
    if (!f.is_open()) {
        cerr << "[morph] ERROR: cannot open plan '" << path << "'"
             << " (set MORPH_PLAN to its path)" << endl;
        return;
    }
    string line;
    getline(f, line);                       // header
    int nmoves = 0;
    while (getline(f, line)) {
        if (line.empty()) continue;
        for (char &c : line) if (c == ',') c = ' ';
        istringstream ss(line);
        int k, fx, fy, fz, tx, ty, tz;
        if (!(ss >> k >> fx >> fy >> fz >> tx >> ty >> tz)) continue;
        if ((int)g_steps.size() <= k) g_steps.resize(k + 1);
        g_steps[k].push_back({Cell3DPosition(fx, fy, fz), Cell3DPosition(tx, ty, tz)});
        if ((int)g_done.size() <= k) { g_done.resize(k + 1); g_warned.resize(k + 1); }
        g_done[k].push_back(0);
        g_warned[k].push_back(0);
        ++nmoves;
    }
    cout << "[morph] loaded " << nmoves << " moves over " << g_steps.size()
         << " steps from " << path << endl;
}

}  // namespace

MorphILPCode::MorphILPCode(Catoms3DBlock *host) : Catoms3DBlockCode(host), module(host) {}

void MorphILPCode::startup() {
    // MORPH_PROBE: dump what VisibleSim itself considers a legal single rotation from here, so the
    // planner's rule can be checked against ground truth instead of a geometric guess.
    if (getenv("MORPH_PROBE")) {
        const vector<Cell3DPosition> reach =
            Catoms3DMotionEngine::getAllReachablePositions(module);
        cout << "[probe] pos=" << module->position
             << " ori=" << (int)module->orientationCode << " reach=";
        for (const Cell3DPosition &c : reach) cout << c << ";";
        cout << endl;
    }
    // MORPH_DUMPRULES: emit the connector geometry the planner needs to reproduce
    // Catoms3DMotionEngine::canMoveTo exactly. The motion-rule tables themselves are static and
    // are transcribed in morph/catoms_rules.py; what cannot be transcribed is which cell each
    // connector faces, so read it straight from the simulator.
    if (getenv("MORPH_DUMPRULES")) {
        cout << "[rules] pos=" << module->position
             << " ori=" << (int)module->orientationCode
             << " inverted=" << (module->areOrientationsInverted(0) ? 1 : 0) << " conn=";
        for (uint8_t c = 0; c < 12; ++c) {
            Cell3DPosition p;
            if (module->getNeighborPos(c, p))
                cout << (int)c << ":" << (p[0] - module->position[0]) << ","
                     << (p[1] - module->position[1]) << ","
                     << (p[2] - module->position[2]) << ";";
        }
        cout << endl;
    }
    loadPlan();
    // every module wakes up at step 0; the interruption payload is the step index
    if (!g_steps.empty())
        scheduler->schedule(new InterruptionEvent<int>(scheduler->now() + stepPeriod(), module, 0));
}

void MorphILPCode::processLocalEvent(EventPtr pev) {
    Catoms3DBlockCode::processLocalEvent(pev);

    if (pev->eventType != EVENT_INTERRUPTION) return;
    auto itev = std::static_pointer_cast<InterruptionEvent<int>>(pev);
    const int step = itev->data;
    if (step < 0) return;

    // Execute the earliest still-outstanding move that leaves MY current cell. Scanning all
    // steps up to now (not just this one) makes replay self-healing: if a module was still
    // rotating when its step fired, it simply performs the move on a later tick.
    const int upto = std::min(step, (int)g_steps.size() - 1);
    bool acted = false;
    for (int k = 0; k <= upto && !acted; ++k) {
        for (size_t i = 0; i < g_steps[k].size(); ++i) {
            if (g_done[k][i]) continue;
            const PlannedMove &m = g_steps[k][i];
            if (!(m.from == module->position)) continue;
            // The planner models rotations exactly (morph/catoms_rules.py mirrors
            // Catoms3DMotionEngine), so every planned move must be performable as a real
            // rotation. There is deliberately no teleport fallback: if the simulator refuses,
            // that is a planner bug and must be reported, not papered over.
            if (module->canMoveTo(m.to) && module->moveTo(m.to)) {
                g_done[k][i] = 1;
                ++g_rotations;
                acted = true;
            } else if (!g_warned[k][i]) {
                // A refusal can be transient: VisibleSim will not rotate about a pivot that is
                // itself moving. Leave the move outstanding so a later tick retries it, and
                // report it once. Anything still pending at the end is a genuine planner error.
                g_warned[k][i] = 1;
                ++g_refused;
                cerr << "[morph] refused as a rotation (will retry): " << m.from << " -> "
                     << m.to << " (planned for step " << k << ")" << endl;
            }
            break;
        }
    }

    const int next = step + 1;
    if (next < (int)g_steps.size() + GRACE_TICKS) {
        scheduler->schedule(new InterruptionEvent<int>(scheduler->now() + stepPeriod(), module, next));
        return;
    }
    // last tick: every module reports where it ended up, so the replay's final configuration can
    // be compared against the target shape independently of the planner
    cout << "[morph] final " << module->position << endl;
    if (module->blockId == 1) {
        int pending = 0;
        for (size_t k = 0; k < g_done.size(); ++k)
            for (char d : g_done[k]) if (!d) ++pending;
        cout << "[morph] plan complete: " << g_rotations << " rotation(s), "
             << g_refused << " refused, " << pending << " move(s) never executed" << endl;
        for (size_t k = 0; k < g_done.size(); ++k)
            for (size_t i = 0; i < g_done[k].size(); ++i)
                if (!g_done[k][i])
                    cout << "[morph]   pending step " << k << ": " << g_steps[k][i].from
                         << " -> " << g_steps[k][i].to << endl;
    }
}

string MorphILPCode::onInterfaceDraw() {
    ostringstream ss;
    ss << "morph ILP plan: " << g_steps.size() << " steps\n"
       << "rotations " << g_rotations << " / refused " << g_refused;
    return ss.str();
}
