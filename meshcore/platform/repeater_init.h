#pragma once
template<typename Storage>
static bool begin_repeater(MyMesh &mesh, Storage &fs)
{
    IdentityStore store(fs, "/identity");
    store.begin();
    if (!store.load("_main", mesh.self_id)) {
        do {
            mesh.self_id = radio_new_identity();
        } while (mesh.self_id.pub_key[0] == 0 || mesh.self_id.pub_key[0] == 255);
        if (!store.save("_main", mesh.self_id)) {
            Serial.println("Error: cannot save identity");
            return false;
        }
    }
    mesh.begin(&fs);
    return true;
}
