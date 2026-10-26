#ifndef MorphILPCode_H_
#define MorphILPCode_H_

#include <string>
#include <vector>

#include "robots/catoms3D/catoms3DSimulator.h"
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "robots/catoms3D/catoms3DMotionEngine.h"
#include "motion/teleportationEvents.h"
#include "events/events.h"

using namespace Catoms3D;

/// One planned relocation, indexed by POSITION (not by module id, so we never depend on how
/// VisibleSim numbers its blocks): "whoever is standing on `from` moves to `to`".
struct PlannedMove {
    Cell3DPosition from, to;
};

/**
 * Replays a morph plan produced by the global ILP planner (see morph/planner.py).
 *
 * The planner guarantees, for every step, that the structure stays connected, that simultaneously
 * moving catoms keep their spacing, that no catom enters a tight space, and that every move is a
 * rotation about an occupied pivot. This block code just executes it: a module wakes up once per
 * planned step, and if a move leaves its current cell it performs it -- preferring a real Catoms3D
 * rotation, and falling back to a teleportation only if the rotation is geometrically unavailable.
 */
class MorphILPCode : public Catoms3DBlockCode {
private:
    Catoms3DBlock *module;
public:
    explicit MorphILPCode(Catoms3DBlock *host);
    ~MorphILPCode() override = default;

    void startup() override;
    void processLocalEvent(EventPtr pev) override;
    std::string onInterfaceDraw() override;

    /** needed to associate the code with a module */
    static BlockCode *buildNewBlockCode(BuildingBlock *host) {
        return new MorphILPCode(static_cast<Catoms3DBlock *>(host));
    }
};

#endif /* MorphILPCode_H_ */
