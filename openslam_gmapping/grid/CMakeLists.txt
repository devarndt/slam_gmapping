# Grid library - map storage and serialization
add_library(grid STATIC map_serializer.cpp)
target_link_libraries(grid)

# Test program for map serialization
add_executable(map_serializer_test map_serializer_test.cpp)
target_link_libraries(map_serializer_test grid)

install(TARGETS grid DESTINATION lib)
install(TARGETS map_serializer_test DESTINATION bin)
