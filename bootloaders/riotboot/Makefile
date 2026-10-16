# Default RIOT bootloader
APPLICATION = riotboot

# Include riotboot flash partition functionality
USEMODULE += riotboot_slot

# Extra bootloader modules requested by the application build (e.g.
# riotboot_bootguard for confirmed-boot + rollback), forwarded through the
# RIOTBOOT_USEMODULE environment variable.
USEMODULE += $(RIOTBOOT_USEMODULE)

# We don't want to re-configure any hardware
CFLAGS += -DDISABLE_BOARD_INIT=1
CFLAGS += -DDISABLE_CPU_INIT=1

include ../riotboot_common.mk
