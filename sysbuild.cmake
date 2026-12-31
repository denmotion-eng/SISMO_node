# SISMO node, sysbuild checks (step 10b, docs/dfu.md section 6): no image
# is signed with a missing key or with a public NCS key.

foreach(key_var SB_CONFIG_BOOT_SIGNATURE_KEY_FILE SB_CONFIG_SECURE_BOOT_SIGNING_KEY_FILE)
  set(key_file "${${key_var}}")
  if(key_file STREQUAL "" OR NOT EXISTS "${key_file}")
    message(FATAL_ERROR "SISMO: signing key ${key_var}='${key_file}' not found. "
      "Set SISMO_KEY_DIR to the folder holding sismo_mcuboot_p256.pem and "
      "sismo_b0n_p256.pem (docs/dfu.md section 6).")
  endif()
  cmake_path(ABSOLUTE_PATH key_file NORMALIZE OUTPUT_VARIABLE key_abs)
  cmake_path(ABSOLUTE_PATH ZEPHYR_BASE NORMALIZE OUTPUT_VARIABLE zb_abs)
  cmake_path(GET zb_abs PARENT_PATH ncs_abs)
  string(FIND "${key_abs}" "${ncs_abs}" in_sdk)
  if(in_sdk EQUAL 0)
    message(FATAL_ERROR "SISMO: signing key ${key_var}='${key_file}' is inside the SDK "
      "(a public key). Use the SISMO keys (docs/dfu.md section 6).")
  endif()
endforeach()