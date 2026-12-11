cmake_minimum_required(VERSION 3.20)

add_executable(FreeformTrajPlanAdaptiveSlicingDistributionTest main.cpp)
target_link_libraries(FreeformTrajPlanAdaptiveSlicingDistributionTest
    PRIVATE
        SMRobotSpray::SprayFreeformTrajPlan)
target_compile_features(FreeformTrajPlanAdaptiveSlicingDistributionTest PRIVATE cxx_std_17)
set_target_properties(FreeformTrajPlanAdaptiveSlicingDistributionTest PROPERTIES
    FOLDER tests/SMRobotSpray/SprayFreeformTrajPlan)
add_test(
    NAME FreeformTrajPlanAdaptiveSlicingDistributionTest
    COMMAND $<TARGET_FILE:FreeformTrajPlanAdaptiveSlicingDistributionTest>)
set_tests_properties(FreeformTrajPlanAdaptiveSlicingDistributionTest PROPERTIES
    LABELS "SMRobotSpray;SprayFreeformTrajPlan;AdaptiveSlicing")
