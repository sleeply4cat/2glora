if(IDF_TARGET STREQUAL "esp32c3")
    set(radio_deps c3radio esp_driver_tsens)
else()
    set(radio_deps espdr rf_config rf_layout)
    set(power_source "kiss_power.cpp")
endif()

if(NOT DEFINED MC_ROLE)
    idf_component_register(PRIV_REQUIRES ${radio_deps} esp_timer esp_driver_usb_serial_jtag esp_driver_tsens spiffs mbedtls bootloader_support)
    return()
endif()

if(MC_ROLE STREQUAL "kiss")
    set(k "${CMAKE_CURRENT_LIST_DIR}/../kiss")
    set(mc "${CMAKE_CURRENT_LIST_DIR}/../upstream")
    set(ed "${CMAKE_CURRENT_LIST_DIR}/../deps/Crypto")
    set(gen "${CMAKE_CURRENT_BINARY_DIR}/kiss")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
        "${k}/prepare.py" "${k}/../patches/kiss.patch" "${mc}/examples/kiss_modem/KissModem.cpp"
        "${mc}/examples/kiss_modem/KissModem.h")
    execute_process(COMMAND python3 "${k}/prepare.py" "${gen}" COMMAND_ERROR_IS_FATAL ANY)
    idf_component_register(SRCS "kiss_main.c" ${power_source}
        "${k}/adapter.cpp" "${gen}/KissModem.cpp"
        "${mc}/src/Identity.cpp" "${mc}/src/Utils.cpp"
        "${gen}/fe.c" "${gen}/ge.c" "${gen}/keypair.c" "${gen}/key_exchange.c"
        "${gen}/sc.c" "${gen}/sha512.c" "${gen}/sign.c"
        "${ed}/BigNumberUtil.cpp" "${ed}/Crypto.cpp" "${ed}/Curve25519.cpp"
        "${ed}/Ed25519.cpp" "${ed}/Hash.cpp" "${ed}/SHA512.cpp"
        PRIV_INCLUDE_DIRS "../platform" "${k}" "${k}/compat" "${gen}" "../compat" "${mc}/src" "${ed}"
        PRIV_REQUIRES ${radio_deps} nvs_flash mbedtls esp_timer)
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=reorder -Wno-error=format)
    return()
endif()

set(mc "${CMAKE_CURRENT_LIST_DIR}/../upstream")
if(NOT EXISTS "${mc}/src/Mesh.cpp")
    message(FATAL_ERROR "Install the pinned MeshCore upstream checkout before building")
endif()
set(overlay "${CMAKE_CURRENT_BINARY_DIR}/meshcore")
set(prepare "${CMAKE_CURRENT_LIST_DIR}/../tools/prepare_roles.py")
if(IDF_TARGET STREQUAL "esp32s3")
    set(schedule_arg --s3)
    set(schedule_headers "${overlay}/src")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CMAKE_CURRENT_LIST_DIR}/../patches/s3_schedule.patch")
endif()
execute_process(COMMAND python3 "${prepare}" "${mc}" "${overlay}" ${schedule_arg} COMMAND_ERROR_IS_FATAL ANY)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${prepare}" "${CMAKE_CURRENT_LIST_DIR}/../patches/roles.patch")
set(core "${mc}/src")
set(helpers "${core}/helpers")
if(MC_ROLE STREQUAL "companion")
    set(role "${mc}/examples/companion_radio")
    set(role_extra "${role}/DataStore.cpp" "../platform/usb_frames.cpp")
    set(is_companion 1)
    set(role_source "${overlay}/examples/companion_radio/MyMesh.cpp")
elseif(MC_ROLE STREQUAL "repeater")
    set(role "${mc}/examples/simple_repeater")
    set(is_companion 0)
    set(role_source "${overlay}/examples/simple_repeater/MyMesh.cpp")
else()
    message(FATAL_ERROR "Unknown MC_ROLE ${MC_ROLE}")
endif()

set(source_files Identity Mesh Utils)
list(TRANSFORM source_files PREPEND "${core}/")
list(TRANSFORM source_files APPEND ".cpp")
list(APPEND source_files "${overlay}/src/Dispatcher.cpp" "${overlay}/src/Packet.cpp")
set(helper_files AdvertDataHelpers BaseChatMesh ClientACL CommonGpsPrefs
    ConfigSerializer DynamicConfigSerializer IdentityStore RegionMap
    TransportKeyStore TxtDataHelpers)
list(TRANSFORM helper_files PREPEND "${helpers}/")
list(TRANSFORM helper_files APPEND ".cpp")
list(APPEND helper_files "${overlay}/src/helpers/StaticPoolPacketManager.cpp")
set(ed "${CMAKE_CURRENT_LIST_DIR}/../deps/Crypto")
set(crypto "${mc}/lib/ed25519/fe.c" "${mc}/lib/ed25519/ge.c" "${mc}/lib/ed25519/key_exchange.c"
    "${mc}/lib/ed25519/keypair.c" "${mc}/lib/ed25519/sc.c" "${mc}/lib/ed25519/sha512.c"
    "${mc}/lib/ed25519/sign.c"
    "${ed}/BigNumberUtil.cpp" "${ed}/Crypto.cpp" "${ed}/Curve25519.cpp"
    "${ed}/Ed25519.cpp" "${ed}/Hash.cpp" "${ed}/SHA512.cpp")

idf_component_register(
    SRCS "roles.cpp" "../variants/2glora_s3/target.cpp"
         "../platform/compat.cpp" "${role_source}" "${overlay}/src/helpers/CommonCLI.cpp"
         "${overlay}/src/helpers/CommonRadioPrefs.cpp" ${role_extra} ${source_files} ${helper_files} ${crypto}
    PRIV_INCLUDE_DIRS ${schedule_headers} "${overlay}" "../variants/2glora_s3" "../compat" "../platform" "${role}" "${core}" "${helpers}" "${mc}/lib/ed25519" "${ed}"
    PRIV_REQUIRES ${radio_deps} esp_timer esp_driver_usb_serial_jtag esp_driver_tsens spiffs mbedtls bootloader_support
)
target_compile_definitions(${COMPONENT_LIB} PRIVATE ESP32 MC_COMPANION=${is_companion}
    LORA_FREQ=2447.0 LORA_BW=125.0 LORA_SF=7 LORA_CR=5 LORA_TX_POWER=18 MAX_LORA_TX_POWER=20
    "ALLOWED_REPEAT_FREQ_RANGE={TX_MIN_HZ/1000u,TX_MAX_HZ/1000u}"
    MAX_GROUP_CHANNELS=8 MAX_CONTACTS=64 MAX_NEIGHBOURS=32 OFFLINE_QUEUE_SIZE=12
    MESH_PACKET_LOGGING=0)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-error=reorder -Wno-error=format -Wno-error=format-overflow)
if(IDF_TARGET STREQUAL "esp32c3")
    # Pinned upstream clears ContactInfo and ClientInfo with memset.
    target_compile_options(${COMPONENT_LIB} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:-Wno-error=class-memaccess>")
endif()
