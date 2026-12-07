#include "jiggleDeformer.h"

#include <maya/MFnPlugin.h>
#include <maya/MGlobal.h>
#include <maya/MProfiler.h>

namespace
{
constexpr const char* paintMaps[] = {"weights", "stiffnessMap", "dampingMap", "jiggleMap", "contactMap"};

MStatus setPaintable(const char* map, bool enable)
{
    MString command = enable ? "makePaintable -attrType multiFloat -sm deformer jiggleDeformer "
                             : "makePaintable -remove jiggleDeformer ";
    return MGlobal::executeCommand(command + map);
}

MStatus loadPythonTools(const MString& directory)
{
    // Hex encoding passes the UTF-8 path as data, including quotes and backslashes.
    constexpr char hex[] = "0123456789abcdef";
    MString encoded;
    for (const unsigned char* byte = reinterpret_cast<const unsigned char*>(directory.asUTF8()); *byte; ++byte)
    {
        const char pair[] = {hex[*byte >> 4], hex[*byte & 15], '\0'};
        encoded += pair;
    }

    MString command = "import importlib.util as _jiggle_import\n"
                      "from pathlib import Path as _JigglePath\n"
                      "import sys as _jiggle_sys\n"
                      "_jiggle_spec = _jiggle_import.spec_from_file_location('jiggle_deformer', "
                      "_JigglePath(bytes.fromhex('";
    command += encoded;
    command += "').decode('utf-8')) / 'jiggle_deformer.py')\n"
               "_jiggle_module = _jiggle_import.module_from_spec(_jiggle_spec)\n"
               "_jiggle_spec.loader.exec_module(_jiggle_module)\n"
               "_jiggle_sys.modules['jiggle_deformer'] = _jiggle_module\n"
               "jiggle_deformer = _jiggle_module\n";
    return MGlobal::executePythonCommand(command);
}
}

MStatus initializePlugin(MObject obj)
{
    MStatus status;
    MFnPlugin plugin(obj, "JiggleDeformer", "1.0", "Any", &status);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    status = plugin.registerNode("jiggleDeformer", JiggleDeformer::kTypeId,
                                 JiggleDeformer::creator, JiggleDeformer::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);
    JiggleDeformer::profilerCategory = MProfiler::addCategory("JiggleDeformer", "Steps of the jiggleDeformer");

    for (const char* map : paintMaps)
        if (!setPaintable(map, true))
            MGlobal::displayWarning(MString("JiggleDeformer could not register paint map: ") + map);

    if (!loadPythonTools(plugin.loadPath()))
        MGlobal::displayWarning("JiggleDeformer could not load its companion Python tools.");
    else if (!MGlobal::executeCommand(
                 "global proc string createJiggleDeformer()\n"
                 "{\n"
                 "    return python(\"jiggle_deformer.create_jiggle_deformer()\");\n"
                 "}\n"))
        MGlobal::displayWarning("JiggleDeformer could not register the MEL creation helper.");

    return MS::kSuccess;
}

MStatus uninitializePlugin(MObject obj)
{
    MFnPlugin plugin(obj);
    CHECK_MSTATUS_AND_RETURN_IT(plugin.deregisterNode(JiggleDeformer::kTypeId));

    for (const char* map : paintMaps)
        if (!setPaintable(map, false))
            MGlobal::displayWarning(MString("JiggleDeformer could not remove paint map: ") + map);

    MProfiler::removeCategory("JiggleDeformer");
    return MS::kSuccess;
}
