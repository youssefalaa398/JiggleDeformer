#include "jiggleDeformer.h"

#include <maya/MFnPlugin.h>
#include <maya/MGlobal.h>
#include <maya/MProfiler.h>


MStatus initializePlugin(MObject obj)
{
    MStatus status;
    MFnPlugin plugin(obj, "JiggleDeformer", "1.0", "Any");

    // A category for this node's events in Maya's Profiler window (Windows > General Editors >
    // Profiler): each step of deform() shows up there with its time.
    JiggleDeformer::profilerCategory = MProfiler::addCategory("JiggleDeformer", "Steps of the jiggleDeformer");

    // Register the node
    status = plugin.registerNode("jiggleDeformer", JiggleDeformer::kTypeId,
                                 JiggleDeformer::creator, JiggleDeformer::initialize,
                                 MPxNode::kDeformerNode);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    // Make the maps paintable with the Paint Attributes Tool
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer jiggleDeformer weights;");
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer jiggleDeformer stiffnessMap;");
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer jiggleDeformer dampingMap;");
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer jiggleDeformer jiggleMap;");
    MGlobal::executeCommand("makePaintable -attrType multiFloat -sm deformer jiggleDeformer contactMap;");

    // Load the Python tools: scripts/jiggle_deformer.py, which the build copies next to the .mll.
    // The folder the plug-in was loaded from is added to Python's search path.
    // reload() makes sure changes to the .py are picked up when the plug-in is reloaded.
    MString pythonCommand;
    pythonCommand += "import sys\n";
    pythonCommand += "import importlib\n";
    pythonCommand += "jiggle_plugin_folder = r'";
    pythonCommand += plugin.loadPath();
    pythonCommand += "'\n";
    pythonCommand += "if jiggle_plugin_folder not in sys.path:\n";
    pythonCommand += "    sys.path.append(jiggle_plugin_folder)\n";
    pythonCommand += "import jiggle_deformer\n";
    pythonCommand += "importlib.reload(jiggle_deformer)\n";
    MGlobal::executePythonCommand(pythonCommand);

    // MEL command:  createJiggleDeformer()
    // Only calls the Python function, so existing MEL scripts and shelf buttons keep working.
    MGlobal::executeCommand(
        "global proc string createJiggleDeformer()\n"
        "{\n"
        "    return python(\"jiggle_deformer.create_jiggle_deformer()\");\n"
        "}\n");

    return MS::kSuccess;
}

MStatus uninitializePlugin(MObject obj)
{
    MStatus status;
    MFnPlugin plugin(obj);

    // Remove the paintable maps
    MGlobal::executeCommand("makePaintable -remove jiggleDeformer weights;");
    MGlobal::executeCommand("makePaintable -remove jiggleDeformer stiffnessMap;");
    MGlobal::executeCommand("makePaintable -remove jiggleDeformer dampingMap;");
    MGlobal::executeCommand("makePaintable -remove jiggleDeformer jiggleMap;");
    MGlobal::executeCommand("makePaintable -remove jiggleDeformer contactMap;");

    // Deregister the node
    status = plugin.deregisterNode(JiggleDeformer::kTypeId);
    CHECK_MSTATUS_AND_RETURN_IT(status);

    MProfiler::removeCategory("JiggleDeformer");

    return MS::kSuccess;
}
