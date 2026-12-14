#===================== Integration tests configuration ========================#
# Integration tests of Usart module on target (STM32C0, compile and link only). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Usart.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Usart.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Usart
    TEST_SOURCE     ItTest_Usart.c
    SOURCES         ItTarget_Usart.c    # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget), SysTick handler
                    Usart_Lib           # Module under test
                    Rcc_Lib             # SysTick interval of the reference time base
                    Gpio_Lib            # Pull-up of the single wire line
    TIMEOUT         90
)
