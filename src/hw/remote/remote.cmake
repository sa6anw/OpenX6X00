# HW_BACKEND=remote (src/hw/remote/README.md), included from src/CMakeLists.txt. The local radio underneath:
# the stub on a PC, hw_x6200.c on the X6200 (local.h). The PC also gets the test server
target_sources(${PROJECT_NAME} PUBLIC
    hw/remote/hw_remote.c hw/remote/remote_net.c hw/remote/remote_rx.c hw/remote/remote_tx.c hw/remote/proto/rproto.c)
# audio.c sends the apps' audio to the server while the modem is keyed (remote_tx.h)
target_compile_definitions(${PROJECT_NAME} PRIVATE HW_REMOTE=1)
if(HOST_BUILD)
    target_sources(${PROJECT_NAME} PUBLIC hw/remote/local_stub.c)
    set(HW_LIBS m)
    add_executable(remote-fake-server hw/remote/tools/fake_server.c hw/remote/proto/rproto.c)
    target_link_libraries(remote-fake-server PRIVATE m)
else()
    target_sources(${PROJECT_NAME} PUBLIC hw/remote/local_x6200.c hw/x6200/ext_page.c)
    set(HW_LIBS aether_x6200_control)
endif()
