// The OndselSolver side of tools/vs-ondsel: builds each assembly through
// OndselSolver's ASMT classes, as FreeCAD's assembly workbench does, solves it
// as that does (`runPreDrag`) and writes down what it made of it.
//
//     ondsel-run <list> <repeats> <out>
//
// Each line of <list> is the path of an assembly, written as lines of
// whitespace-separated words (a quaternion's vector part first):
//
//     part <name> <x> <y> <z> <qx> <qy> <qz> <qw>
//     marker <part, or - for the assembly> <name> <x> <y> <z> <qx> <qy> <qz> <qw>
//     joint <kind> <name> <marker I> <marker J> [<field> <value>]
//
// a marker as `/OndselAssembly/<name>` or `/OndselAssembly/<part>/<name>`. Each
// is built and solved <repeats> times, each time afresh, timed around
// `runPreDrag` alone. Then, into <out>, tab-separated, a line for the case and
// one for each of its parts:
//
//     case <path> <solved 0|1> <median ms> <joints with an equation dropped> <what was thrown>
//     part <name> <x> <y> <z> <qx> <qy> <qz> <qw>
//
// "-" for none. "Solved" is that nothing was thrown, which is how FreeCAD
// tells; the joints are those that OndselSolver took an equation of out of the
// solve as redundant, which it does without saying.
//
// OndselSolver is LGPL; this is built against its source (see CMakeLists.txt),
// outside the gcs workspace and package.

#include <algorithm>
#include <chrono>
#include <exception>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "OndselSolver/ASMTAngleJoint.h"
#include "OndselSolver/ASMTAssembly.h"
#include "OndselSolver/ASMTCylindricalJoint.h"
#include "OndselSolver/ASMTFixedJoint.h"
#include "OndselSolver/ASMTMarker.h"
#include "OndselSolver/ASMTNoRotationJoint.h"
#include "OndselSolver/ASMTParallelAxesJoint.h"
#include "OndselSolver/ASMTPart.h"
#include "OndselSolver/ASMTPerpendicularJoint.h"
#include "OndselSolver/ASMTPlanarJoint.h"
#include "OndselSolver/ASMTPointInPlaneJoint.h"
#include "OndselSolver/ASMTPrincipalMassMarker.h"
#include "OndselSolver/ASMTRevoluteJoint.h"
#include "OndselSolver/ASMTScrewJoint.h"
#include "OndselSolver/ASMTSimulationParameters.h"
#include "OndselSolver/ASMTSphSphJoint.h"
#include "OndselSolver/ASMTSphericalJoint.h"
#include "OndselSolver/ASMTTranslationalJoint.h"
#include "OndselSolver/ASMTUniversalJoint.h"
#include "OndselSolver/CREATE.h"
#include "OndselSolver/Constraint.h"
#include "OndselSolver/Joint.h"
#include "OndselSolver/System.h"

using namespace MbD;

namespace {

std::string oneLine(std::string text)
{
    for (auto& c : text) {
        if (c == '\t' || c == '\n' || c == '\r') {
            c = ' ';
        }
    }
    return text.empty() ? "-" : text;
}

template<typename T>
void place(T& item, const std::vector<double>& v, size_t from)
{
    item->setPosition3D(v[from], v[from + 1], v[from + 2]);
    // OndselSolver's own order: the scalar part first.
    item->setQuarternions(v[from + 6], v[from + 3], v[from + 4], v[from + 5]);
}

std::vector<double> numbers(std::istringstream& words, size_t count)
{
    std::vector<double> out(count);
    for (auto& x : out) {
        if (!(words >> x)) {
            throw std::runtime_error("a number is missing");
        }
    }
    return out;
}

std::shared_ptr<ASMTJoint> joint(const std::string& kind)
{
    static const std::map<std::string, std::function<std::shared_ptr<ASMTJoint>()>> kinds = {
        {"Fixed", [] { return CREATE<ASMTFixedJoint>::With(); }},
        {"Revolute", [] { return CREATE<ASMTRevoluteJoint>::With(); }},
        {"Cylindrical", [] { return CREATE<ASMTCylindricalJoint>::With(); }},
        {"Translational", [] { return CREATE<ASMTTranslationalJoint>::With(); }},
        {"Spherical", [] { return CREATE<ASMTSphericalJoint>::With(); }},
        {"Planar", [] { return CREATE<ASMTPlanarJoint>::With(); }},
        {"Universal", [] { return CREATE<ASMTUniversalJoint>::With(); }},
        {"ParallelAxes", [] { return CREATE<ASMTParallelAxesJoint>::With(); }},
        {"Perpendicular", [] { return CREATE<ASMTPerpendicularJoint>::With(); }},
        {"Angle", [] { return CREATE<ASMTAngleJoint>::With(); }},
        {"SphSph", [] { return CREATE<ASMTSphSphJoint>::With(); }},
        {"PointInPlane", [] { return CREATE<ASMTPointInPlaneJoint>::With(); }},
        {"NoRotation", [] { return CREATE<ASMTNoRotationJoint>::With(); }},
        {"Screw", [] { return CREATE<ASMTScrewJoint>::With(); }},
    };
    auto found = kinds.find(kind);
    if (found == kinds.end()) {
        throw std::runtime_error("no joint " + kind);
    }
    return found->second();
}

void value(const std::shared_ptr<ASMTJoint>& j, const std::string& field, double x)
{
    if (field == "theIzJz") {
        std::dynamic_pointer_cast<ASMTAngleJoint>(j)->theIzJz = x;
    }
    else if (field == "distanceIJ") {
        std::dynamic_pointer_cast<ASMTSphSphJoint>(j)->distanceIJ = x;
    }
    else if (field == "offset") {
        std::dynamic_pointer_cast<ASMTPointInPlaneJoint>(j)->offset = x;
    }
    else if (field == "pitch") {
        std::dynamic_pointer_cast<ASMTScrewJoint>(j)->pitch = x;
    }
    else {
        throw std::runtime_error("no field " + field);
    }
}

std::shared_ptr<ASMTAssembly> build(const std::string& path)
{
    std::ifstream file(path);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    auto assembly = CREATE<ASMTAssembly>::With();
    assembly->setName("OndselAssembly");
    auto simulation = CREATE<ASMTSimulationParameters>::With();
    simulation->settstart(0.0);
    simulation->settend(0.0);
    simulation->sethmin(1.0e-9);
    simulation->sethmax(1.0);
    simulation->sethout(0.04);
    simulation->seterrorTol(1.0e-6);
    assembly->setSimulationParameters(simulation);
    std::map<std::string, std::shared_ptr<ASMTPart>> parts;
    std::string line;
    while (std::getline(file, line)) {
        std::istringstream words(line);
        std::string what;
        if (!(words >> what)) {
            continue;
        }
        if (what == "part") {
            std::string name;
            words >> name;
            auto part = CREATE<ASMTPart>::With();
            part->setName(name);
            // As FreeCAD's assembly workbench has it.
            auto mass = ASMTPrincipalMassMarker::With();
            mass->setMass(1.0);
            mass->setDensity(1.0);
            mass->setMomentOfInertias(1.0, 1.0, 1.0);
            part->setPrincipalMassMarker(mass);
            place(part, numbers(words, 7), 0);
            assembly->addPart(part);
            parts[name] = part;
        }
        else if (what == "marker") {
            std::string owner, name;
            words >> owner >> name;
            auto marker = CREATE<ASMTMarker>::With();
            marker->setName(name);
            place(marker, numbers(words, 7), 0);
            if (owner == "-") {
                assembly->addMarker(marker);
            }
            else {
                parts.at(owner)->addMarker(marker);
            }
        }
        else if (what == "joint") {
            std::string kind, name, i, j;
            words >> kind >> name >> i >> j;
            auto made = joint(kind);
            made->setName(name);
            made->setMarkerI(i);
            made->setMarkerJ(j);
            std::string field;
            double x = 0;
            while (words >> field >> x) {
                value(made, field, x);
            }
            assembly->addJoint(made);
        }
        else {
            throw std::runtime_error("no line " + what);
        }
    }
    return assembly;
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc < 4) {
        std::cerr << "usage: ondsel-run <list> <repeats> <out>\n";
        return 2;
    }
    std::ifstream list(argv[1]);
    const int repeats = std::max(1, std::stoi(argv[2]));
    std::ofstream out(argv[3]);
    out.precision(17);
    std::string path;
    while (std::getline(list, path)) {
        if (path.empty()) {
            continue;
        }
        std::vector<double> times;
        std::shared_ptr<ASMTAssembly> assembly;
        bool solved = false;
        std::string thrown = "-";
        for (int r = 0; r < repeats; ++r) {
            try {
                assembly = build(path);
            }
            catch (const std::exception& e) {
                thrown = std::string("built: ") + e.what();
                assembly.reset();
                break;
            }
            const auto start = std::chrono::steady_clock::now();
            try {
                assembly->runPreDrag();
                solved = true;
                thrown = "-";
            }
            catch (const std::exception& e) {
                solved = false;
                thrown = e.what();
            }
            catch (...) {
                solved = false;
                thrown = "(not a std::exception)";
            }
            const auto took = std::chrono::steady_clock::now() - start;
            times.push_back(std::chrono::duration<double, std::milli>(took).count());
        }
        double median = 0.0;
        if (!times.empty()) {
            std::sort(times.begin(), times.end());
            median = times[times.size() / 2];
        }
        std::string dropped;
        if (assembly && assembly->mbdSystem && assembly->mbdSystem->jointsMotions) {
            for (auto& j : *assembly->mbdSystem->jointsMotions) {
                bool any = false;
                if (j->constraints) {
                    for (auto& constraint : *j->constraints) {
                        any = any || constraint->isRedundant();
                    }
                }
                if (any) {
                    dropped += (dropped.empty() ? "" : ",") + j->name;
                }
            }
        }
        out << "case\t" << path << '\t' << (solved ? 1 : 0) << '\t' << median << '\t'
            << oneLine(dropped) << '\t' << oneLine(thrown) << '\n';
        if (assembly) {
            for (auto& part : *assembly->parts) {
                double x = 0, y = 0, z = 0, q0 = 1, q1 = 0, q2 = 0, q3 = 0;
                part->getPosition3D(x, y, z);
                part->getQuarternions(q0, q1, q2, q3);
                out << "part\t" << part->name << '\t' << x << '\t' << y << '\t' << z << '\t' << q1
                    << '\t' << q2 << '\t' << q3 << '\t' << q0 << '\n';
            }
        }
        out.flush();
    }
    return 0;
}
