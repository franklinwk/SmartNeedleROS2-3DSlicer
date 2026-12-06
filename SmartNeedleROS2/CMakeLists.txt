set(MODULE_NAME SmartNeedleROS2)
slicerMacroBuildScriptedModule(
  NAME ${MODULE_NAME}
  SCRIPTS
    ${MODULE_NAME}.py
    ${MODULE_NAME}Lib/__init__.py
    ${MODULE_NAME}Lib/Registration.py
  RESOURCES
    Resources/Icons/${MODULE_NAME}.png
    Resources/ZFrameConfigs/zframe001/zframe001.txt
    Resources/ZFrameConfigs/zframe001/zframe001-model.vtk
  WITH_GENERIC_TESTS
)
if(BUILD_TESTING)
  slicer_add_python_unittest(SCRIPT ${MODULE_NAME}.py)
endif()
