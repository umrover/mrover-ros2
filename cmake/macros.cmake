find_program(CLANG_TIDY_PROGRAM clang-tidy-18)

# General macro to enable properties for MRover targets (and not 3rd party).
macro(mrover_target name)
    if (MROVER_CLANG_TIDY)
        if (NOT CLANG_TIDY_PROGRAM)
            message(FATAL_ERROR "Clang tidy requested but executable not found")
        endif ()
        message(STATUS "Enabling static analysis for target ${name}")
        set_target_properties(${name} PROPERTIES CXX_CLANG_TIDY "${CLANG_TIDY_PROGRAM}")
    endif ()
endmacro()

macro(mrover_add_header_only_library name includes)
    add_library(${name} INTERFACE)
    mrover_target(${name})
    target_include_directories(${name} INTERFACE ${includes})
    rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
    target_link_libraries(${name} INTERFACE ${cpp_typesupport_target})
endmacro()

macro(mrover_add_library name sources includes)
    file(GLOB_RECURSE LIBRARY_SOURCES CONFIGURE_DEPENDS ${sources})
    add_library(${name} ${ARGV3} ${LIBRARY_SOURCES})
    mrover_target(${name})
    target_include_directories(${name} PUBLIC ${includes})
    rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
    target_link_libraries(${name} ${cpp_typesupport_target})
endmacro()

macro(mrover_add_node name sources)
    file(GLOB_RECURSE NODE_SOURCES CONFIGURE_DEPENDS ${sources})
    add_executable(${name} ${NODE_SOURCES})
    mrover_target(${name})
    if (ARGV3)
        target_precompile_headers(${name} PRIVATE ${ARGV3})
    endif ()
    rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
    target_link_libraries(${name} ${cpp_typesupport_target})
    install(
        TARGETS ${name}
        DESTINATION lib/${PROJECT_NAME}
    )
    mrover_add_node_gtest(${name} ${sources})
endmacro()

macro(mrover_add_component name sources includes)
    # Create Composition Library
    mrover_add_library(${name}_component ${sources} ${includes} SHARED)
    rosidl_target_interfaces(${name}_component ${PROJECT_NAME} "rosidl_typesupport_cpp")
    foreach(node ${ARGN})
        rclcpp_components_register_nodes(${name}_component "mrover::${node}")
    endforeach()
    target_compile_definitions(${name}_component PRIVATE "COMPOSITION_BUILDING_DLL")
    install(CODE "execute_process( \
    COMMAND ${CMAKE_COMMAND} -E create_symlink \
    ${CMAKE_BINARY_DIR}/lib${name}_component.so \
    \${CMAKE_INSTALL_PREFIX}/lib/lib${name}_component.so \
    )"
)
endmacro()  

macro(mrover_executable_from_component name main_file)
    mrover_add_node(${name} ${main_file})
    target_link_libraries(${name} ${ARGN})
endmacro()

macro(mrover_link_component name)
    target_link_libraries(${name}_component ${ARGN})
endmacro()

macro(mrover_ament_component name)
    ament_target_dependencies(${name}_component ${ARGN})
endmacro()

macro(mrover_add_node_gtest node_name node_sources)
    file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS "tests/${node_name}/*.cpp")
    if (TEST_SOURCES)
        file(GLOB_RECURSE NODE_SOURCES CONFIGURE_DEPENDS ${node_sources})
        ament_add_gtest(test_${node_name} tests/main.cpp ${TEST_SOURCES} ${NODE_SOURCES})
        mrover_target(test_${node_name})
        target_compile_options(test_${node_name} PRIVATE -fprofile-instr-generate -fcoverage-mapping -fprofile-list=${CMAKE_CURRENT_SOURCE_DIR}/tests/coverage_ignore.list)
        # Apple's linker doesn't support -Wl,--wrap
        if (APPLE)
            target_link_options(test_${node_name} PRIVATE -fprofile-instr-generate -Wl,-e,___wrap_main)
        else ()
            # can't use -e on Linux otherwise C runtime is not properly initialized
            target_link_options(test_${node_name} PRIVATE -fprofile-instr-generate -Wl,--wrap=main)
        endif ()
        target_include_directories(test_${node_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
        # use a deferred call here because we need to wait until after
        # target_link_libraries is called on the main node
        cmake_language(DEFER CALL link_test_deps ${node_name})
    else()
        message("No tests found for node ${node_name}")
    endif()
endmacro()

function(link_test_deps node_name)
    get_target_property(DEPS ${node_name} LINK_LIBRARIES)
    if (DEPS)
        target_link_libraries(test_${node_name} ${DEPS})
    endif()
endfunction()
