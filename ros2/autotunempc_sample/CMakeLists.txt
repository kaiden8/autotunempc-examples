cmake_minimum_required(VERSION 3.16)
project(autotunempc_codegen NONE)
# Optional hook. The ament_python build already runs scripts/compile_codegen.sh.
add_custom_target(rt_oracle ALL
  COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/scripts/compile_codegen.sh"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
  COMMENT "Compile the CasADi real-time NLP oracle"
  VERBATIM)
