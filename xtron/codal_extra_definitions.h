#pragma once

/* Configuration from third_party/codal-xtron/target-locked.json */
#define DEVICE_SRAM_BASE                    0x200000EC
#define DEVICE_SRAM_END                     0x20040000
#define DEVICE_STACK_BASE                   DEVICE_SRAM_END
#define DEVICE_STACK_SIZE                   2048
#define DEVICE_HEAP_ALLOCATOR               1
#define DEVICE_TAG                          0
#define SCHEDULER_TICK_PERIOD_US            4000
#define EVENT_LISTENER_DEFAULT_FLAGS        MESSAGE_BUS_LISTENER_QUEUE_IF_BUSY
#define MESSAGE_BUS_LISTENER_MAX_QUEUE_DEPTH 10
#define USE_ACCEL_LSB                       0
#define DEVICE_DEFAULT_SERIAL_MODE          SYNC_SLEEP
#define DEVICE_COMPONENT_COUNT              60
#define DEVICE_DEFAULT_PULLMODE             PullMode::None
#define DEVICE_PANIC_HEAP_FULL              1
#define DEVICE_DMESG_BUFFER_SIZE            2048
#define CODAL_DEBUG                         CODAL_DEBUG_DISABLED
#define DEVICE_USB                          1
#define CODAL_TIMESTAMP                     uint64_t
#define PROCESSOR_WORD_TYPE                 uint32_t
