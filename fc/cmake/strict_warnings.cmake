# Defensiva varningar för vår egen kod (app-target), inte för Zephyr-kärnan.
# Används av fc/CMakeLists.txt och alla testsviter i fc/tests/.
# -Werror kommer från CONFIG_COMPILER_WARNINGS_AS_ERRORS i prj.conf.
# Zephyr sätter redan -Wall, -Wdouble-promotion, -Wpointer-arith och -fno-common.

set(DRONE_WARNINGS_COMMON
  -Wextra
  -Wshadow
  -Wundef
  -Wcast-align
  -Wcast-qual
  -Wconversion
  -Wsign-conversion
  -Wfloat-equal
  -Wformat=2
  -Wnull-dereference
  -Wlogical-op
  -Wduplicated-cond
  -Wduplicated-branches
  -Wswitch-enum
  -Wvla
)
set(DRONE_WARNINGS_CXX
  -Wold-style-cast
  -Wuseless-cast
  -Wnon-virtual-dtor
  -Woverloaded-virtual
)

function(drone_strict_warnings target)
  # Zephyrs headers klarar inte de här flaggorna (inline-funktioner och
  # makron med implicita konverteringar och C-casts). Som system-headers
  # tystas varningar i dem men inte i vår kod. GCC ignorerar -I för en
  # katalog som också ges med -isystem.
  get_target_property(zephyr_dirs zephyr_interface INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(${target} SYSTEM PRIVATE ${zephyr_dirs})

  # Stackgränsen gäller den riktiga koden. ASan lägger skyddszoner runt
  # lokala variabler, så där blir ramarna flera gånger större.
  if(NOT CONFIG_ASAN)
    target_compile_options(${target} PRIVATE -Wstack-usage=512)
  endif()

  target_compile_options(${target} PRIVATE
    ${DRONE_WARNINGS_COMMON}
    $<$<COMPILE_LANGUAGE:CXX>:${DRONE_WARNINGS_CXX}>
  )
endfunction()
