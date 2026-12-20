#pragma once
template<typename Port>
static void check_cli(MyMesh &mesh, Port &port)
{
    static char command[160];
    static size_t used;
    static bool oversized;
    static bool after_cr;
    unsigned budget = 512;
    while (budget-- && port.available()) {
        const int value = port.read();
        const bool paired = after_cr && value == '\n';
        after_cr = value == '\r';
        if (paired) continue;
        if (value == '\r' || value == '\n') {
            if (oversized) {
                port.println("Error: command too long");
            } else {
                char reply[168]{};
                command[used] = 0;
                mesh.handleCommand(0, command, reply);
                if (*reply) port.println(reply);
            }
            used = 0;
            oversized = false;
        } else if (used < sizeof(command) - 1) {
            if (value >= 32 && value <= 126) command[used++] = value;
        } else {
            oversized = true;
        }
    }
}
