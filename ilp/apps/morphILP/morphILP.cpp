#include <iostream>

#include "robots/catoms3D/catoms3DSimulator.h"
#include "robots/catoms3D/catoms3DBlockCode.h"
#include "morphILPCode.h"

using namespace std;
using namespace Catoms3D;

int main(int argc, char **argv) {
    cout << "\033[1;33m" << "Morph (ILP plan replay) on Catoms3D ..." << "\033[0m" << endl;

    createSimulator(argc, argv, MorphILPCode::buildNewBlockCode);
    deleteSimulator();

    return 0;
}
