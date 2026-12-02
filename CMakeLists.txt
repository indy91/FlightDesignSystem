# Version
cmake_minimum_required(VERSION 3.23)
#Project
project(Flight-Design-System)
#wxWidgets
find_package(wxWidgets REQUIRED COMPONENTS net core base)
if(wxWidgets_USE_FILE) # not defined in CONFIG mode
    include(${wxWidgets_USE_FILE})
endif()
#Executable
add_executable(Flight-Design-System WIN32)
# Sub-projects
add_subdirectory(src)
#Executable output directory
set_target_properties(Flight-Design-System PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/bin")
#libraries
target_link_libraries(Flight-Design-System ${wxWidgets_LIBRARIES})