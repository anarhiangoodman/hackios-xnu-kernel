/* ------------------------------------------------------------------------ */
/* USB command channel: a small fastboot-protocol server.                    */
/*                                                                          */
/* Host side (stock `fastboot` tool):                                        */
/*   fastboot stage payload.bin    download a new "XNUP" payload            */
/*   fastboot oem run [N]          run its kernel (optionally stop at N)    */
/*   fastboot getvar result        blocks until the kernel is back          */
/*   fastboot get_staged log.txt   fetch loader + kernel log                */
/*   fastboot oem hang             stop petting the watchdog (test)         */
/*   fastboot reboot               cold reset                               */

#define USB_EP_OUT   0x01
#define USB_EP_IN    0x81
#define USB_CHUNK    (1024 * 1024)

static usb_device_protocol *USB;
static int download_to_ramdisk;     /* set by "oem ramdisk" for the one download that follows */
static uint8_t *usb_rx_buf, *usb_tx_buf;
static int usb_connected;

static const uint8_t usb_dev_desc[18] = { 18, 1, 0x10, 0x02, 0, 0, 0, 64, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_ss_dev_desc[18] = { 18, 1, 0x00, 0x03, 0, 0, 0, 9, 0xd1, 0x18, 0x0d, 0xd0, 0x00, 0x01, 1, 2, 3, 1 };
static const uint8_t usb_cfg_desc[32] = {
	9, 2, 32, 0, 1, 1, 0, 0x80, 0x50,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,   /* fastboot interface */
	7, 5, USB_EP_IN, 2, 0x00, 0x02, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x02, 0,
};
static const uint8_t usb_ss_cfg_desc[44] = {
	9, 2, 44, 0, 1, 1, 0, 0x80, 0x10,
	9, 4, 0, 0, 2, 0xff, 0x42, 0x03, 4,
	7, 5, USB_EP_IN, 2, 0x00, 0x04, 0,   6, 0x30, 4, 0, 0, 0,
	7, 5, USB_EP_OUT, 2, 0x00, 0x04, 0,  6, 0x30, 4, 0, 0, 0,
};
static const uint8_t usb_qualifier[10] = { 10, 6, 0x00, 0x02, 0xff, 0xff, 0xff, 64, 1, 0 };
static const uint8_t usb_bos[42] = {
	5, 0x0f, 42, 0, 3,
	7, 0x10, 0x02, 0x06, 0, 0, 0,
	10, 0x10, 0x03, 0x00, 0x0e, 0x00, 0x01, 0x07, 0x65, 0x00,
	20, 0x10, 0x0a, 0x00, 0x01, 0, 0, 0, 0x00, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0x00, 0xb0, 0x40, 0x0a, 0x00,
};
static const uint8_t usb_str0[4] = { 4, 3, 0x09, 0x04 };
static const uint8_t usb_str_mfr[8] = { 8, 3, 'X', 0, 'N', 0, 'U', 0 };
static const uint8_t usb_str_prod[20] = { 20, 3, 'x', 0, 'n', 0, 'u', 0, 'l', 0, 'o', 0, 'a', 0, 'd', 0, 'e', 0, 'r', 0 };
static const uint8_t usb_str_serial[20] = { 20, 3, 'x', 0, 'n', 0, 'u', 0, 'l', 0, 'o', 0, 'a', 0, 'd', 0, 'e', 0, 'r', 0 };
static const uint8_t usb_str_iface[18] = { 18, 3, 'f', 0, 'a', 0, 's', 0, 't', 0, 'b', 0, 'o', 0, 'o', 0, 't', 0 };

static void EFIAPI
usb_dummy_notify(void *event, void *ctx)
{
}

static int
usb_start(void)
{
	static const efi_guid usb_guid = QCOM_USB_DEVICE_GUID;
	static const efi_guid init_guid = QCOM_USB_INIT_EVENT_GUID;
	static const void *cfg = usb_cfg_desc, *ss_cfg = usb_ss_cfg_desc;
	static const void *strings[5] = { usb_str0, usb_str_mfr, usb_str_prod, usb_str_serial, usb_str_iface };
	static usb_device_descriptor_set set;
	static int start_attempted;
	void *event, *interface, *rx, *tx;

	if (USB != NULL || start_attempted) {
		return USB != NULL;
	}
	/* Ask the platform to bring the controller up in peripheral mode (as the stock fastboot does). */
	if (!EFI_ERROR(BS->create_event_ex(0x200 /* EVT_NOTIFY_SIGNAL */, 8 /* TPL_CALLBACK */, usb_dummy_notify, NULL,
	    &init_guid, &event))) {
		BS->signal_event(event);
		BS->close_event(event);
	}
	if (EFI_ERROR(BS->locate_protocol(&usb_guid, NULL, &interface))) {
		print("usb: device protocol not found\n");
		return 0;
	}
	usb_device_protocol *device = interface;
	set.device_descriptor = usb_dev_desc;
	set.descriptors = &cfg;
	set.ss_device_descriptor = usb_ss_dev_desc;
	set.ss_descriptors = &ss_cfg;
	set.device_qualifier = usb_qualifier;
	set.bos = usb_bos;
	set.string_count = 5;
	set.strings = strings;
	/* Leave partial initialization to reset; firmware teardown is unverified. */
	start_attempted = 1;
	efi_status s = device->start_ex(&set);
	if (EFI_ERROR(s)) {
		print("usb: start failed %x\n", s);
		return 0;
	}
	if (EFI_ERROR(device->allocate_transfer_buffer(USB_CHUNK, &rx)) ||
	    EFI_ERROR(device->allocate_transfer_buffer(USB_CHUNK, &tx))) {
		print("usb: no transfer buffers\n");
		return 0;
	}
	usb_rx_buf = rx;
	usb_tx_buf = tx;
	USB = device;
	print("usb: started\n");
	return 1;
}

#include "loader_06a_screen_ui.inc"

#include "loader_06b_android_slot.inc"

/* LC-USB-BEGIN -- extracted verbatim by tools/test-loader-lifecycle.py.
 * Each endpoint has one owned request. Only a successful, full-sized transfer event with
 * the recorded buffer and a byte count within its submitted length may end that request.
 * Active/unknown statuses keep ownership; malformed records and CompleteError isolate the
 * endpoint until reset. Cancelled releases without delivery; CompleteOK may deliver bytes.
 * Disconnects invalidate owned requests. Timeouts invalidate IN replies and OUT data, while
 * OUT command receives remain valid across idle polls. A command completed during an IN
 * wait retains its buffer until usb_rx or usb_poll_command delivers it exactly once.
 * All waits have a three-second bound in running/held/fault states and ten seconds otherwise.
 * A stale IN request may request one abort; its return never releases the buffer. The
 * shared event verifier handles subsequent terminals while OUT commands remain usable.
 * efi.h has no request id: attribution assumes one unfinished request per endpoint and one
 * terminal per request. Firmware behavior still requires device validation. */
static int usb_rx_queued;       /* usb_poll_command() has left the receive for the next command with the controller */
static uint64_t usb_last_activity_ticks;

static int
usb_recently_active(void)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	if (usb_last_activity_ticks == 0 || freq == 0) {
		return 0;
	}
	return (READ_SYSREG(CNTVCT_EL0) - usb_last_activity_ticks) < (freq / 10ULL);
}
static int usb_out_owned;       /* the OUT buffer is with the controller, its end unconfirmed */
static int usb_in_owned;        /* the IN buffer is with the controller, its end unconfirmed */
static int usb_out_lost;        /* structurally isolated: an external reset is the recovery boundary */
static int usb_in_lost;
static void *usb_out_buf;       /* what the owned request submitted, kept to verify the notification */
static uint64_t usb_out_len;
static int64_t usb_command_bytes = -1;   /* OUT purpose/result: -1 data, 0 waiting command, >0 completed command */
static void *usb_in_buf;
static uint64_t usb_in_len;
static int usb_out_invalid;     /* the owned request was left by a timeout or a disconnect: its terminal may
                                 * still come, but its bytes may no longer be handed to a caller */
static int usb_in_invalid;
static uint64_t usb_in_since;   /* submit time: elapsed time permits an abort request, never buffer reuse */
static int usb_in_abort_requested;   /* at most one abort for the recorded request */
static int usb_in_recoveries;   /* bounds firmware abort calls across this loader session */

static void
usb_stop_endpoint(int out, const char *why)
{
	if (out) {
		if (!usb_out_lost) {
			print("usb: OUT %s: the buffer stays with the controller, reboot to start over\n", why);
			usb_out_lost = 1;
		}
	} else if (!usb_in_lost) {
		print("usb: IN %s: the buffer stays with the controller, reboot to start over\n", why);
		usb_in_lost = 1;
	}
}

/* a transfer event below the transfer struct cannot name an endpoint or a buffer: with one
 * on hand the loader keeps no in-flight claim it cannot still account for */
static void
usb_short_event_stops_all(void)
{
	if (usb_out_owned || usb_rx_queued) {
		usb_stop_endpoint(1, "event too short to attribute");
	}
	if (usb_in_owned) {
		usb_stop_endpoint(0, "event too short to attribute");
	}
}

/* the shared rule for usb_wait and usb_poll_command: verify one transfer notification against
 * the endpoint's recorded request before anything is reused, and the caller has proven the
 * event carries a full transfer struct. 1: verified CompleteOK of a deliverable request,
 * record released, *bytes is the answer; 2: verified Cancelled, record released as a failure
 * without bytes; 3: the terminal of a request a timeout or a disconnect had marked
 * undeliverable: record released, *bytes unread, the wait ends without a delivery; 0: keep
 * everything as it is (isolated, no recorded request, Active, undocumented value); -1: the
 * endpoint was structurally isolated and its buffer stays with the controller */
static int
usb_notification(int out, const usb_device_event_data *data, uint64_t *bytes)
{
	void *sub = out ? usb_out_buf : usb_in_buf;
	uint64_t sub_len = out ? usb_out_len : usb_in_len;

	if (out ? usb_out_lost : usb_in_lost) {
		return 0;   /* isolated keeps its buffer and its flags: a late event changes nothing */
	}
	if (out ? !usb_out_owned : !usb_in_owned) {
		return 0;   /* nothing on file: a late duplicate of an old request changes nothing */
	}
	if (sub == NULL) {
		usb_stop_endpoint(out, "request on file without its submitted buffer");
		return -1;
	}
	if (data->transfer.data_buffer != sub) {
		usb_stop_endpoint(out, "notification for a buffer the loader did not submit");
		return -1;
	}
	if (data->transfer.status == UsbDeviceTransferStatusActive ||
	    data->transfer.status > UsbDeviceTransferStatusCompleteError) {
		return 0;   /* the controller may still work on the buffer: no read, no release, no resend */
	}
	if (data->transfer.status == UsbDeviceTransferStatusCancelled) {
		if (data->transfer.bytes_completed > sub_len) {
			usb_stop_endpoint(out, "Cancelled over a length that was not submitted");
			return -1;   /* overlong like an over-OK: structurally unsound, nothing releases */
		}
		if (out) {
			usb_out_owned = 0;    /* the request ended as a failure: its record ends with it */
			usb_rx_queued = 0;
			usb_out_invalid = 0;
		} else {
			usb_in_owned = 0;
			usb_in_invalid = 0;
		}
		return 2;   /* no success bytes and no dispatch; a later normal submit may go */
	}
	if (data->transfer.status != UsbDeviceTransferStatusCompleteOK) {
		usb_stop_endpoint(out, "CompleteError with buffer-return semantics unproven");
		return -1;
	}
	if (data->transfer.bytes_completed > sub_len) {
		usb_stop_endpoint(out, "completed more bytes than submitted");
		return -1;
	}
	*bytes = data->transfer.bytes_completed;
	if (out) {
		usb_out_owned = 0;    /* this notification is the firmware's confirmation of the end */
		usb_rx_queued = 0;    /* the queue's claim on the buffer ends with the transfer it covered */
		if (usb_out_invalid) {
			usb_out_invalid = 0;
			return 3;       /* a timeout or disconnect already ended the caller's interest */
		}
	} else {
		usb_in_owned = 0;
		if (usb_in_invalid) {
			usb_in_invalid = 0;
			return 3;
		}
	}
	return 1;
}

/* A stale reply may be aborted, but only a verified terminal can release its buffer.
 * Event handling stays in usb_wait/usb_poll_command so an OUT completion cannot be lost
 * while the IN abort is pending. A request with no terminal remains owned until reset. */
#define USB_IN_STALE_SECONDS    5
#define USB_IN_RECOVER_LIMIT    3

static int
usb_abort_stale_in(const char *why)
{
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0);
	uint64_t age;

	if (USB == NULL || !usb_in_owned) {
		return 0;
	}
	if (usb_in_lost || usb_in_abort_requested) {
		return -1;
	}
	age = usb_in_since ? (READ_SYSREG(CNTVCT_EL0) - usb_in_since) / (freq ? freq : 1) : 0;
	if (!usb_in_invalid && usb_in_since != 0 && age < USB_IN_STALE_SECONDS) {
		return -1;      /* young: its transfer may still be running, nothing to recover */
	}
	if (usb_in_recoveries >= USB_IN_RECOVER_LIMIT || USB->abort_xfer == NULL) {
		return -1;
	}
	usb_in_recoveries++;
	usb_in_abort_requested = 1;
	(void)USB->abort_xfer(USB_EP_IN);
	print("usb: IN abort requested before %s after %d s (attempt %d); awaiting verified terminal\n",
	    why, age, (uint64_t)usb_in_recoveries);
	return -1;
}

#define USB_IDLE_WAIT_SECONDS   10  /* a plain command loop: long enough for one staged megabyte */

static int64_t
usb_wait(uint8_t endpoint, int deliver)
{
	/* static: a long transfer is many short waits, and the watchdog must be fed across them */
	static uint64_t last_pet;
	uint64_t freq = READ_SYSREG(CNTFRQ_EL0), began = READ_SYSREG(CNTVCT_EL0);

	for (;;) {
		uint32_t msg = UsbDeviceEventNoEvent;
		uint64_t size = 0, bytes = 0;
		usb_device_event_data data;

		if (EFI_ERROR(USB->handle_event(&msg, &size, &data))) {
			msg = UsbDeviceEventNoEvent;   /* a failed call delivered no event to read */
		}
		/* a completion in hand is verified before the budget: one arriving at the deadline
		 * must not be thrown away; every path that keeps waiting passes the budget check */
		if (msg == UsbDeviceEventDeviceStateChange) {
			/* no union field is read before the event's own payload was size-checked */
			if (size >= sizeof(data.device_state)) {
				int was_connected = usb_connected;
				usb_connected = (data.device_state == UsbDeviceStateConnected);
				if (data.device_state != UsbDeviceStateConnected) {
					if (usb_command_bytes > 0) {
						usb_command_bytes = 0;
					}
					/* a disconnect ends this wait; the records stay on file, marked so a
					 * terminal that still arrives only releases them, delivers nothing */
					if (usb_out_owned) {
						usb_out_invalid = 1;
					}
					if (usb_in_owned) {
						usb_in_invalid = 1;
					}
					return -1;
				}
				if (!was_connected && endpoint == 0xff) {
					/* a link wait exists to learn of the connection: the command loop must
					 * return and submit, holding every record exactly as it stands */
					return 0;
				}
			}
			/* a reconnect on an already-up link or an unreadable state says nothing about a
			 * transfer: keep waiting, resend nothing, clear nothing */
		} else if (msg == UsbDeviceEventTransferNotification) {
			if (size < sizeof(data.transfer)) {
				usb_short_event_stops_all();   /* nothing readable names the request it ends */
				return -1;
			}
			if (data.transfer.endpoint_index == USB_EP_OUT || data.transfer.endpoint_index == USB_EP_IN) {
				/* the other endpoint's terminal is booked here so its record finishes
				 * even while this side waits */
				int kept = usb_notification(data.transfer.endpoint_index == USB_EP_OUT, &data, &bytes);
				if (data.transfer.endpoint_index == USB_EP_OUT && endpoint != USB_EP_OUT &&
				    kept == 1 && usb_command_bytes == 0) {
					usb_command_bytes = (int64_t)bytes;
				}
				if (data.transfer.endpoint_index == endpoint) {
					if (kept == 1 && deliver) {
						return (int64_t)bytes;
					}
					if (kept != 0) {
						/* recycled without a valid wait, ended as a failure, or isolated */
						return -1;
					}
				}
			}
		}
		/* the wait is bounded in every state: a host that went away must never keep this core
		 * from reaching the commands that end the state. The held, running and fault states
		 * keep the three-second rule they had, because those are the states a command may have
		 * to end; a plain command loop gets the longer limit, which is still short enough to
		 * serve a reboot and long enough for one staged megabyte to run to its end. */
		uint64_t limit = (running_live != NULL || kernel_resources_held || firmware_fault)
		    ? 3 * freq : USB_IDLE_WAIT_SECONDS * freq;
		if (READ_SYSREG(CNTVCT_EL0) - began > limit) {
			/* A command receive stays valid across idle polls; the command loop resumes the
			 * same request. Abandoned data receives and IN replies only release late bytes. */
			if (usb_out_owned && usb_command_bytes < 0) {
				usb_out_invalid = 1;
			}
			if (usb_in_owned) {
				usb_in_invalid = 1;
			}
			return -1;   /* both endpoints stay owned: a later terminal may still finish them */
		}
		if (READ_SYSREG(CNTVCT_EL0) - last_pet > freq) {
			last_pet = READ_SYSREG(CNTVCT_EL0);
			wdt_pet();
		}
		ui_tick();
	}
}

static int64_t
usb_rx(uint8_t *buf, uint64_t len, int command_wait)
{
	/* Request an IN abort before waiting for the next OUT command. Its terminal is handled
	 * by the same wait as other transfer events; no buffer changes at this boundary. */
	(void)usb_abort_stale_in("the next command");
	if (usb_command_bytes > 0) {
		if (!command_wait || buf != usb_out_buf || len != usb_out_len) {
			return -1;
		}
		int64_t n = usb_command_bytes;
		usb_command_bytes = 0;
		return n;
	}
	if (usb_out_lost) {
		usb_wait(0xff, 0);    /* bounded and watchdog-feeding, so the caller's loop cannot spin */
		return -1;            /* the isolated channel keeps its buffer: no new send, no overwrite */
	}
	if (usb_rx_queued) {
		/* the pending request stays exactly as it was submitted: only a caller using the
		 * recorded buffer and length may take it over */
		if (buf != usb_out_buf || len != usb_out_len) {
			return -1;      /* refused: the on-file request and its ownership are untouched */
		}
		usb_rx_queued = 0;      /* (every command is received the same way, into the same buffer) */
	} else {
		if (usb_out_owned) {
			/* the record alone says the buffer is with the controller (a timeout or a
			 * disconnect left it there): sending again would hand the same buffer twice */
			return usb_wait(USB_EP_OUT, 1);   /* wait out the terminal that will release it */
		}
		if (EFI_ERROR(USB->send(USB_EP_OUT, len, buf))) {
			return -1;
		}
		usb_out_owned = 1;      /* the submit record is written only for a send that succeeded */
		usb_out_buf = buf;      /* the notification is only believed for this buffer and length */
		usb_out_len = len;
		usb_command_bytes = command_wait ? 0 : -1;
		usb_out_invalid = 0;    /* a new request starts with a fresh delivery state */
	}
	return usb_wait(USB_EP_OUT, 1);
}

static int64_t
usb_tx(const uint8_t *data, uint64_t len)
{
	if (usb_in_lost) {
		return -1;          /* isolated: no memcpy over the buffer the controller kept, no send */
	}
	if (usb_in_owned && usb_abort_stale_in("a reply") < 0) {
		return -1;          /* the old send still holds the buffer: no memcpy over it, no send */
	}
	if (data != usb_tx_buf) {
		memcpy(usb_tx_buf, data, len);
	}
	if (EFI_ERROR(USB->send(USB_EP_IN, len, usb_tx_buf))) {
		return -1;
	}
	usb_in_owned = 1;
	usb_in_since = READ_SYSREG(CNTVCT_EL0);
	usb_in_abort_requested = 0;
	usb_in_buf = usb_tx_buf;    /* the notification is only believed for this buffer and length */
	usb_in_len = len;
	usb_in_invalid = 0;         /* a new request starts with a fresh delivery state */
	return usb_wait(USB_EP_IN, 1);
}
/* LC-USB-END */

static int
fastboot_idle_resident(void)
{
	return usb_menu_interrupted && !boot_fallback_active && running_live == NULL &&
	    !kernel_resources_held && !firmware_fault && !held_irq_masked &&
	    !usb_out_lost && !usb_in_lost;
}

/* LC-FB-BEGIN -- extracted verbatim by tools/test-loader-lifecycle.py: both reply forms pack
 * into their own stack buffers, so usb_tx stays the one place allowed to touch usb_tx_buf
 * (rev3 review: a reply written while the IN transfer was owned or lost overwrote the
 * controller's buffer before usb_tx's guard ran). Both loops carry a hard limit. */
static void
fb_reply(const char *code, const char *text)
{
	char msg[64];
	uint32_t n = 0;

	for (; *code && n < sizeof(msg) - 1; code++) {
		msg[n++] = (uint8_t)*code;
	}
	for (; *text && n < sizeof(msg) - 1; text++) {
		msg[n++] = (uint8_t)*text;
	}
	usb_tx((const uint8_t *)msg, n);
}

static void
fb_reply_data(uint64_t len)
{
	char msg[13] = "DATA00000000";
	for (int i = 0; i < 8; i++) {
		msg[4 + i] = "0123456789abcdef"[(len >> (28 - 4 * i)) & 0xf];
	}
	usb_tx((const uint8_t *)msg, 12);
}
/* LC-FB-END */

/* LC-BID-BEGIN -- extracted verbatim by tools/test-loader-buildid.py: what the image says it
 * is. LOADER_BUILD_ID names the source commit the build was made from: build.sh passes a full
 * 40-hex BUILD_ID in from outside the source, the build manifest pairs that value with the
 * artifact hash recorded after the link. The artifact hash stays out of the image: a file that
 * contains its own hash changes that hash by being written. The identifier supports what the
 * image claims to be; the manifest and the load record are what back what actually ran, and
 * neither is a cryptographic proof of the running code. An unset value reports "unknown" as
 * it is, and build.sh warns at the build that produced it. */
#ifndef LOADER_BUILD_ID
#define LOADER_BUILD_ID "unknown"   /* no build-time id was given: the answer says so */
#endif
/* LOADER_VERSION: what the boot menu and "getvar version-bootloader" show, from build.sh: a release
 * tag (v0.2.5), or the 12-hex commit of xnuloader/ plus "-dirty" when the sources differ from it.
 * The prefix lets tools/release/build-release.py read the value back out of the built image. */
#ifndef LOADER_VERSION
#define LOADER_VERSION "unknown"    /* a compile without build.sh */
#endif
static const char loader_version_tag[] = "XNULOADER-VERSION:" LOADER_VERSION;

static const char *
loader_version(void)
{
	return loader_version_tag + sizeof("XNULOADER-VERSION:") - 1;
}

/* the identity variables of "fastboot getvar", answered through fb_reply: 1 when this var was
 * one of them; the reply packer fits 63 characters with the code, so a 40-hex identifier and a
 * 31-character version sit well inside the limit. "version" stays the protocol answer 0.5. */
static int
fb_getvar_identity(const char *var)
{
	if (str_eq(var, "product")) {
		fb_reply("OKAY", "xnuloader");
	} else if (str_eq(var, "version")) {
		fb_reply("OKAY", "0.5");
	} else if (str_eq(var, "build-id")) {
		fb_reply("OKAY", LOADER_BUILD_ID);
	} else if (str_eq(var, "version-bootloader")) {
		fb_reply("OKAY", loader_version());
	} else {
		return 0;
	}
	return 1;
}
/* LC-BID-END */

static int
starts_with(const char *s, const char *prefix)
{
	while (*prefix) {
		if (*s++ != *prefix++) {
			return 0;
		}
	}
	return 1;
}

#include "loader_ramdisk.inc"

/*
 * "oem sh TEXT": hand TEXT to the running kernel's mailbox, where /annibale/bin/annsh finds it
 * through kern.annibale.cmd and runs it; its output arrives in the kernel's log. The text goes in
 * before the sequence number, which is what the kernel's reader checks, and the reply is the new
 * number so the host can find the output that belongs to it. It goes out twice: fastboot prints an
 * INFO line as "(bootloader) N" and drops the text of an OKAY to an oem command.
 */
static void
oem_shell(const char *text)
{
	struct kernel_live *live = (struct kernel_live *)(uintptr_t)running_live;
	uint64_t n = 0;
	uint32_t mark;

	if (live == NULL) {
		fb_reply("FAIL", "no kernel is running");
		return;
	}
	if (live->magic2 != KERNEL_LIVE_MAGIC2 || live->magic3 != KERNEL_LIVE_MAGIC3) {
		fb_reply("FAIL", "this kernel has no command mailbox");
		return;
	}
	while (text[n] != 0) {
		if (n == sizeof(live->cmd) - 1) {
			fb_reply("FAIL", "command longer than 119 characters");
			return;
		}
		n++;
	}
	for (uint64_t i = 0; i <= n; i++) {
		((volatile char *)live->cmd)[i] = text[i];
	}
	__asm__ volatile ("dmb ish" ::: "memory");
	*(volatile uint64_t *)&live->cmd_seq = live->cmd_seq + 1;
	mark = log_len;
	print("%d", live->cmd_seq);
	log_buf[log_len] = 0;
	fb_reply("INFO", log_buf + mark);
	fb_reply("OKAY", log_buf + mark);
	log_len = mark;
}

/*
 * "oem push" and the download after it: a file into the running kernel's inbox, where annsh "pull"
 * finds it (kern.annibale.inbox), so a library can be replaced while iOS runs. The download goes
 * straight into the kernel's buffer, which is the kernel's memory and none of the loader's or the
 * payload's; the length and then the sequence number follow it, the order the kernel reads them in.
 */
static int download_to_inbox;

static struct kernel_live *
inbox_live(void)
{
	struct kernel_live *live = (struct kernel_live *)(uintptr_t)running_live;

	return live != NULL && live->magic2 == KERNEL_LIVE_MAGIC2 && live->magic3 == KERNEL_LIVE_MAGIC3 &&
	    live->magic4 == KERNEL_LIVE_MAGIC4 ? live : NULL;
}

static void
inbox_download(const char *size)
{
	struct kernel_live *live = inbox_live();
	uint64_t total = parse_number(size, 16), got = 0;
	uint8_t *dest;

	download_to_inbox = 0;
	if (live == NULL || total == 0 || total > live->inbox_size) {
		fb_reply("FAIL", live == NULL ? "this kernel has no inbox" : "bad size");
		return;
	}
	dest = (uint8_t *)(uintptr_t)(live->inbox + running_slide);
	fb_reply_data(total);
	while (got < total) {
		uint64_t want = total - got > USB_CHUNK ? USB_CHUNK : total - got;
		int64_t r = usb_rx(usb_rx_buf, want, 0);
		if (r <= 0) {
			break;
		}
		memcpy(dest + got, usb_rx_buf, (size_t)r);
		got += (uint64_t)r;
	}
	if (got != total) {
		fb_reply("FAIL", "short transfer");
		return;
	}
	*(volatile uint64_t *)&live->inbox_len = total;
	__asm__ volatile ("dmb ish" ::: "memory");
	*(volatile uint64_t *)&live->inbox_seq = live->inbox_seq + 1;
	fb_reply("OKAY", "");
}

/* A host command while the boot menu counts down: queries, the log, upload and the screen leave
 * the countdown and the panel alone; a command a running kernel refuses (lc_blocked_cmd: download,
 * oem ramdisk, oem run, flash, ...) ends the menu first, so it cannot boot what the host replaces. */
static void
menu_host_command(const char *cmd)
{
	if (boot_menu_active && lc_blocked_cmd(cmd)) {
		(void)menu_enter_fastboot();
	}
}

/*
 * One command from the host. While a kernel runs on another core (running_live) only what does
 * not disturb it: questions, the screen, the log so far, "oem stop" and "oem sh". While memory and devices
 * are held (kernel_resources_held) the same commands pass and the same ones are refused, with
 * nothing to notify: the transitions live in the LC / LC-ENTER / LC-WATCH / LC-RETURN /
 * LC-WRITE / LC-USB / LC-FB / LC-POLL / LC-EXC
 * blocks and are exercised by tools/test-loader-lifecycle.py.
 */
static void
fb_command(char *cmd)
{
	int live = running_live != NULL;
#ifdef SONGYUAN_PORT
    if (str_eq(cmd,"getvar:platform")) { fb_reply("OKAY","songyuan");return; }
    if (str_eq(cmd,"getvar:songyuan-stage")) { fb_reply("OKAY",live?"runtime":"runtime-ready");return; }
    if (str_eq(cmd,"reboot") && !live) { fb_reply("OKAY","");psci_reset_attempt();firmware_fault=1;return; }
    if (!(starts_with(cmd,"getvar:") || starts_with(cmd,"download:") || str_eq(cmd,"upload") ||
          str_eq(cmd,"oem run") || str_eq(cmd,"oem log") || str_eq(cmd,"oem screenshot") ||
          str_eq(cmd,"oem stop") || starts_with(cmd,"oem sh ") ||
          (live && !firmware_fault && str_eq(cmd,"oem push")))) {
        fb_reply("FAIL","songyuan runtime: command not permitted");return;
    }
#endif
#ifdef SONGYUAN_STAGE1
    if(str_eq(cmd,"reboot")) { fb_reply("OKAY", "");int64_t status=psci_reset_attempt();firmware_fault=1;set_result("reset-failed",(uint64_t)status,0);return; }
    if(str_eq(cmd,"getvar:platform")) { fb_reply("OKAY", "songyuan");return; }
    if(str_eq(cmd,"getvar:songyuan-stage")) { fb_reply("OKAY", "usb-readonly-1");return; }
    if(!(starts_with(cmd,"getvar:") || str_eq(cmd,"upload") ||
         str_eq(cmd,"oem log") || str_eq(cmd,"oem screenshot"))) {
        fb_reply("FAIL","songyuan stage1: read-only USB commands only");return;
    }
#endif


	host_last_cmd = READ_SYSREG(CNTVCT_EL0);
	menu_host_command(cmd);
	{
		if (live && download_to_inbox && starts_with(cmd, "download:")) {
			inbox_download(cmd + 9);
		} else if (starts_with(cmd, "oem push")) {
			download_to_inbox = inbox_live() != NULL;
			fb_reply(download_to_inbox ? "OKAY" : "FAIL", download_to_inbox ? "" : "no kernel with an inbox is running");
		} else if (str_eq(cmd, "oem recovery")) {
			const char *err = menu_enter_fastboot();
			fb_reply(err == NULL ? "OKAY" : "FAIL", err == NULL ? "" : err);
		} else if (lc_cmd_denied(kernel_resources_held, firmware_fault, live, cmd)) {
			fb_reply("FAIL", live ? "a kernel is running (oem stop ends it)"
			    : "a kernel may still hold memory or devices: reboot to start over");
		} else if (ramdisk_command(cmd)) {
			/* The RAM protocol uses the same command protection as legacy downloads. */
		} else if (starts_with(cmd, "oem stop")) {
			/* the kernel looks at this once a second and comes back as it does when its time is up */
			int act = lc_stop_action(kernel_resources_held, live);

			if (act == LC_STOP_HELD) {
				fb_reply("FAIL", "no kernel to notify: memory and devices may still be held (reboot to start over)");
			} else {
				if (act == LC_STOP_NOTIFY) {
					((struct kernel_live *)(uintptr_t)running_live)->stop = 1;
				}
				fb_reply("OKAY", "");
			}
		} else if (starts_with(cmd, "oem sh ")) {
			oem_shell(cmd + 7);
		} else if (starts_with(cmd, "getvar:")) {
			const char *var = cmd + 7;
			if (fb_getvar_identity(var)) {   /* product, version, build-id, version-bootloader: one block */
			} else if (str_eq(var, "max-download-size")) {
				fb_reply("OKAY", (download_to_ramdisk || ramdisk_pending()) ? "0xffffffff" : "0x03700000");
			} else if (str_eq(var, "result")) {
				fb_reply("OKAY", last_result);
			} else if (str_eq(var, "boot-menu")) {   /* "active": result says idle, yet the menu boots on its own */
				fb_reply("OKAY", boot_menu_active ? "active" : "off");
			} else if (str_eq(var, "watchdog")) {
				fb_reply("OKAY", wdt_armed ? "armed" : "off");
			} else if (str_eq(var, "slot-retry-count:a") || str_eq(var, "slot-retry-count:b")) {
				fb_reply("OKAY", "7");
			} else if (str_eq(var, "slot-successful:a") || str_eq(var, "slot-successful:b")) {
				fb_reply("OKAY", "yes");
			} else if (str_eq(var, "slot-unbootable:a") || str_eq(var, "slot-unbootable:b")) {
				fb_reply("OKAY", "no");
			} else if (str_eq(var, "current-slot")) {
				fb_reply("OKAY", "a");
			} else if (str_eq(var, "has-slot:boot")) {
				fb_reply("OKAY", "yes");
			} else if (str_eq(var, "screen") && SCREEN.base != 0) {
				/* width height bytes-per-row format */
				uint32_t w, h, stride, fmt, mark = log_len;
				screenshot_info(running_live, SCREEN.base, SCREEN.width, SCREEN.height, SCREEN.stride, &w, &h, &stride, &fmt);
				print(fmt == 0x6c313072u ? "%d %d %d l10r" : "%d %d %d bgra", (uint64_t)w, (uint64_t)h, (uint64_t)stride);
				log_buf[log_len] = 0;
				fb_reply("OKAY", log_buf + mark);
				log_len = mark;
			} else {
				fb_reply("OKAY", "");
			}
		} else if (starts_with(cmd, "oem ramdisk")) {
			/* "oem ramdisk": the next download is a root image for the resident area; "oem ramdisk none" drops it */
			struct payload_info pi;
			parse_payload(&pi, 0);
			log_len = 0;
			if (!choose_window(&pi) || win_size <= RESIDENT_RD_OFFSET + RESIDENT_RD_RESERVE) {
				fb_reply("FAIL", "no memory window");
				return;
			}
			ramdisk_forget();
			download_to_ramdisk = 1;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "download:")) {
			uint64_t total = parse_number(cmd + 9, 16), got = 0;
			uint64_t limit = PAYLOAD_CONTAINER_MAX;
			uint64_t transfer_base, transfer_total;
			uint8_t *dest = (uint8_t *)PAYLOAD_BASE;
			int streaming = ramdisk_pending();
			int to_ramdisk = download_to_ramdisk || streaming;
			download_to_ramdisk = 0;
			if (streaming) {
				if (!ramdisk_block_size(cmd + 9, &total)) {
					fb_reply("FAIL", "ramdisk block rejected: cancel or begin again");
					return;
				}
				limit = ramdisk_transfer.total - ramdisk_transfer.received;
				dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET + ramdisk_transfer.received);
			} else if (to_ramdisk) {
				limit = win_size - RESIDENT_RD_OFFSET - RESIDENT_RD_RESERVE;
				if (PLAT == &platform_annibale && limit > MAX_RESIDENT_BOOT_SIZE) {
					limit = MAX_RESIDENT_BOOT_SIZE;
				}
				dest = (uint8_t *)(win_base + RESIDENT_RD_OFFSET);
			}
			if (total == 0 || total > limit || total > 0xffffffffULL) {
				fb_reply("FAIL", "bad size");
				return;
			}
			if (to_ramdisk && !streaming) {
				resident_rd_size = 0;
			}
			if (!to_ramdisk) {
				struct payload_header *ph = (struct payload_header *)PAYLOAD_BASE;
				/* the region holds no consumable container before this transfer does (review U1) */
				ph->magic = 0;
				ph->size = 0;
				payload_bytes = 0;
			}
			/* The bar counts what this image has received in total: a streaming block adds to
			 * the bytes already in the resident area, a one-shot upload starts at zero. */
			transfer_base = streaming ? ramdisk_transfer.received : 0;
			transfer_total = streaming ? ramdisk_transfer.total : total;
			ui_stage(to_ramdisk ? "RECEIVING RAMDISK" : "RECEIVING PAYLOAD");
			ui_progress(transfer_base, transfer_total);
			fb_reply_data(total);
			while (got < total) {
				uint64_t want = total - got > USB_CHUNK ? USB_CHUNK : total - got;
				int64_t r = usb_rx(usb_rx_buf, want, 0);
				if (r <= 0) {
					break;
				}
				memcpy(dest + got, usb_rx_buf, (size_t)r);
				got += (uint64_t)r;
				ui_progress(transfer_base + got, transfer_total);
			}
			if (streaming) ramdisk_block_done(total, got);
			if (got == total) {
				if (to_ramdisk && !streaming) {
					resident_rd_size = total;
				} else if (!to_ramdisk) {
					payload_bytes = total;   /* a complete container: parse may trust the header now */
				}
				if (!to_ramdisk) {
					ui_stage("PAYLOAD READY");
				} else if (!ramdisk_pending()) {
					ui_stage("RAMDISK READY");
				}
				fb_reply("OKAY", "");
			} else {
				if (!to_ramdisk) {
					struct payload_header *ph = (struct payload_header *)PAYLOAD_BASE;
					/* a failed transfer publishes nothing: the header its bytes wrote is
					 * erased, so even a complete-looking prefix waits for a full download */
					ph->magic = 0;
					ph->size = 0;
					payload_bytes = got;    /* the real received count stays on record */
				}
				ui_stage("TRANSFER FAILED");
				fb_reply("FAIL", "short download");
			}
		} else if (starts_with(cmd, "upload")) {
			uint64_t sent = 0;
			/* fastboot rejects DATA00000000 without reading the final status. */
			if (staged_len == 0) {
				fb_reply("FAIL", "no staged data");
				return;
			}
			fb_reply_data(staged_len);
			while (sent < staged_len) {
				uint64_t chunk = staged_len - sent > USB_CHUNK ? USB_CHUNK : staged_len - sent;
				if (usb_tx((const uint8_t *)staged_data + sent, chunk) < 0) {
					break;
				}
				sent += chunk;
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem screenshot")) {
			/* stage the active scanout framebuffer; "getvar screen" gives its geometry */
			if (SCREEN.base == 0) {
				fb_reply("FAIL", "no display");
				return;
			}
			staged_data = (const char *)(uintptr_t)screenshot_stage(running_live, SCREEN.base, SCREEN.width, SCREEN.height, SCREEN.stride, &staged_len);
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem stage ")) {
			/* stage LENGTH bytes at ADDRESS (both hex) of the kernel's memory window, also while it
			 * runs: what it keeps there for the host, a screen recording (rec_secs) among them */
			const char *p = cmd + 10;
			uint64_t at, len;

			if (!ramdisk_hex(&p, &at) || *p++ != ' ' || !ramdisk_hex(&p, &len) || *p || len == 0 || win_size == 0 ||
			    at < win_base || at - win_base >= win_size || len > win_size - (at - win_base)) {
				fb_reply("FAIL", "expected ADDRESS LENGTH inside the kernel's memory window");
				return;
			}
			staged_data = (const char *)(uintptr_t)at;
			staged_len = len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem recording")) {
			/* stage what the kernel's display driver recorded (boot-arg rec_secs) */
			if (recording_data == NULL) {
				fb_reply("FAIL", "no recording");
				return;
			}
			staged_data = recording_data;
			staged_len = recording_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem sound")) {
			/* stage what the kernel recorded of the sound (boot-arg rec_sound) */
			if (sound_data == NULL) {
				fb_reply("FAIL", "no sound recording");
				return;
			}
			staged_data = sound_data;
			staged_len = sound_len;
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem clearscreen")) {
			if (SCREEN.base != 0) {
				memset((void *)(uintptr_t)SCREEN.base, 0, (size_t)SCREEN.stride * SCREEN.height);
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem run") || starts_with(cmd, "oem selftest")) {
			int selftest = starts_with(cmd, "oem selftest");
			const char *arg = cmd + 7;
			while (*arg == ' ') {
				arg++;
			}
			int have_cp = selftest || (*arg >= '0' && *arg <= '9');
			uint64_t cp = selftest ? CHECKPOINT_SELFTEST : parse_number(arg, 10);

			fb_reply("OKAY", "");
			log_len = 0;
			print("== XNULOADER run (usb) ==\n");
			ui_stage("BOOTING KERNEL");
			usb_run_requested = 1;
			usb_menu_interrupted = 0;
			int ok = run_kernel(have_cp, cp);
			usb_run_requested = 0;
			if (!ok) {
				set_result("not-started", 0, 0);
				compose_logs(NULL, 0);
				ui_stage("BOOT FAILED");
			} else {
				UI.ready = 0;   /* the panel keeps the kernel's last frame for oem screenshot */
			}
		} else if (starts_with(cmd, "oem hang")) {
			/* the watchdog's reset, from here: with memory and devices held too (a host cold reset),
			 * but not while a kernel runs, which feeds the watchdog itself */
			if (live || !wdt_armed) {
				fb_reply("FAIL", live ? "a kernel is running (oem stop ends it)" : "the watchdog is not armed");
				return;
			}
			fb_reply("OKAY", "watchdog test: not petting any more");
			for (;;) {
			}
		} else if (starts_with(cmd, "oem memmap")) {
			/* the firmware's memory map into the log (then "oem log" and fetch it) */
			print_memory_map();
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "oem logwrite") && loader_slot != 'a') { /* it writes boot_a */
			fb_reply("FAIL", "boot_a does not hold the loader");
		} else if (starts_with(cmd, "oem logwrite")) {
			/* Fallback that lets log land on boot_a when no logdump exists */
			fb_reply("OKAY", "");
			log_fallback_boot_a_allowed = 1;
			flush_log();
			log_fallback_boot_a_allowed = 0;
		} else if (starts_with(cmd, "oem probe")) {
			fb_reply("OKAY", "");
			probe_boot_a();
		} else if (str_eq(cmd, "flash:boot_a") || str_eq(cmd, "flash:boot_b") || str_eq(cmd, "oem flash_boot")) {
			char slot = cmd[0] == 'f' ? cmd[11] : loader_slot; /* has to be the loader's own slot */
			const char *err = slot_flash_boot_image(slot, payload_bytes);
			fb_reply(err == NULL ? "OKAY" : "FAIL", err == NULL ? "" : err);
		} else if (str_eq(cmd, "oem android")) {
			if (kernel_resources_held) {
				fb_reply("FAIL", "kernel resources held: run oem stop first");
			} else {
				const char *err = slot_set_active_other();
				fb_reply(err ? "FAIL" : "OKAY", err ? err : "");
				if (!err) reboot();
			}
		} else if (starts_with(cmd, "oem log")) {
			if (running_live != NULL) {
				compose_live_log(running_live, running_slide);
			} else {
#ifdef SONGYUAN_PORT
                const char *saved=(const char *)(uintptr_t)loader_ctx[CTX_LOG_PA];
                uint64_t length=loader_ctx[CTX_LOG_LEN];
                compose_logs(!kernel_resources_held && saved && length <= (1536u<<10) ? saved:NULL,
                             !kernel_resources_held && saved && length <= (1536u<<10) ? length:0);
#else
				compose_logs(NULL, 0);
#endif
			}
			fb_reply("OKAY", "");
		} else if (starts_with(cmd, "reboot") || starts_with(cmd, "oem reboot")) {
			if (PLAT == &platform_annibale &&
			    (str_eq(cmd, "reboot-bootloader") || str_eq(cmd, "oem reboot-lk"))) {
				if (!spmi_reboot_lk_prepare()) {
					fb_reply("FAIL", "LK reboot target preparation failed");
					return;
				}
			} else if (str_eq(cmd, "reboot-fastboot") || str_eq(cmd, "oem reboot-fastboot")) {
				(void)nvram_fastboot_set();
			}
			fb_reply("OKAY", "");
			if (PLAT == &platform_annibale || kernel_resources_held || firmware_fault) {
				/* annibale matches ArmPsciResetSystemLib; on any platform a held or faulted
				 * state takes the same direct door before the stall and the callbacks. A
				 * return means no reset: the loop below stays usable and owns the cable. */
				int64_t status = psci_reset_attempt();
				print("PSCI SYSTEM_RESET returned %d; USB command loop retained\n", (uint64_t)status);
				set_result("reset-failed", (uint64_t)status, 0);
				compose_logs(NULL, 0);
			} else {
				BS->stall(200000);
				ST->rt->reset_system(0 /* EfiResetCold */, 0, 0, NULL);
			}
		} else {
			fb_reply("FAIL", "unknown command");
		}
	}
}

/*
 * A kernel is running on another core and this one watches it: see whether the host has said
 * something meanwhile, without waiting for it to. This is how a run can be asked to end, and
 * the screen and the log be had while it lasts.
 */
static void
usb_poll_command(void)
{
	uint32_t msg = UsbDeviceEventNoEvent;
	uint64_t size = 0, n;
	usb_device_event_data data;
	char cmd[128];

	if (USB == NULL) {
		return;         /* this run was not started over USB */
	}
	/* LC-POLL-BEGIN -- extracted verbatim by tools/test-loader-lifecycle.py: the queue rules
	 * around the ownership flags of the LC-USB block; a queued request ends only through the
	 * shared verified rule, so the wait and the poll cannot grow two sets of conditions. */
	if (usb_command_bytes > 0) {
		n = (uint64_t)usb_command_bytes;
		usb_command_bytes = 0;
		goto command_ready;
	}
	if (!usb_rx_queued && !usb_out_lost && !usb_out_owned && usb_connected &&
	    !EFI_ERROR(USB->send(USB_EP_OUT, 511, usb_rx_buf))) {
		usb_rx_queued = 1;
		usb_out_owned = 1;
		usb_out_buf = usb_rx_buf;   /* what this queued request submitted, kept for the check */
		usb_out_len = 511;
		usb_command_bytes = 0;
		usb_out_invalid = 0;        /* a new request starts with a fresh delivery state */
	}
	if (EFI_ERROR(USB->handle_event(&msg, &size, &data))) {
		return;         /* a failed call delivered no event to act on */
	}
	if (msg != UsbDeviceEventNoEvent) {
		usb_last_activity_ticks = READ_SYSREG(CNTVCT_EL0);
	}
	if (msg == UsbDeviceEventDeviceStateChange) {
		if (size >= sizeof(data.device_state)) {
			usb_connected = (data.device_state == UsbDeviceStateConnected);
			if (!usb_connected) {
				if (usb_command_bytes > 0) {
					usb_command_bytes = 0;
				}
				/* a disconnect marks the owned records undeliverable: a terminal that
				 * still arrives only releases them, its bytes reach no command */
				if (usb_out_owned) {
					usb_out_invalid = 1;
				}
				if (usb_in_owned) {
					usb_in_invalid = 1;
				}
			}
		}
		return;   /* the cable moved: the queue flag and the ownership records stay as they are */
	}
	if (msg != UsbDeviceEventTransferNotification) {
		return;
	}
	if (size < sizeof(data.transfer)) {
		usb_short_event_stops_all();   /* nothing readable names the request it ends */
		return;
	}
	if (data.transfer.endpoint_index == USB_EP_IN) {
		/* a reply's terminal seen here finishes or isolates its record; its bytes belong
		 * to a caller that already walked away and are not read from this loop */
		usb_notification(0, &data, &n);
		return;
	}
	if (data.transfer.endpoint_index != USB_EP_OUT) {
		return;
	}
	/* a CompleteOK on a downed link is recycled by the shared rule: only a live link may
	 * hand bytes to a command */
	if (usb_notification(1, &data, &n) != 1 || !usb_connected || n == 0) {
		return;         /* kept, failed, isolated, link down or ended empty: the buffer is not read */
	}
command_ready:
	if (n > sizeof(cmd) - 1) {
		n = sizeof(cmd) - 1;
	}
	memcpy(cmd, usb_rx_buf, (size_t)n);
	cmd[n] = 0;
	fb_command(cmd);
	/* LC-POLL-END */
}

static void
usb_command_loop(void)
{
	screen_quiet = 1;
	ui_init();
	for (;;) {
		char cmd[128];
		int64_t n;

		if (!usb_connected || firmware_fault || usb_out_lost || usb_in_lost) {
			ramdisk_fail();
		}
		if (boot_fallback_active && (usb_out_lost || usb_in_lost)) {
			reboot();
		}
		boot_fallback_check();
		if (!usb_connected) {
			/* the link wait ends on a cable event: Connected returns so this loop submits
			 * the first OUT; a disconnect just keeps waiting for the cable to come up */
			ui_stage("WAITING FOR HOST");
			usb_wait(0xff, 0);
			continue;
		}
		n = usb_rx(usb_rx_buf, 511, 1);
		if (n <= 0) {
			continue;
		}
		if (n > (int64_t)sizeof(cmd) - 1) {
			n = sizeof(cmd) - 1;
		}
		memcpy(cmd, usb_rx_buf, (size_t)n);
		cmd[n] = 0;
		fb_command(cmd);
	}
}

/* ------------------------------------------------------------------------ */

efi_status EFIAPI
efi_main(efi_handle image, efi_system_table *st)
{
	static const efi_guid gop_guid = EFI_GOP_GUID;
	struct payload_info pi;

	ST = st;
	BS = st->bs;
	IMAGE = image;
	BS->set_watchdog_timer(0, 0, 0, NULL);
	print("== XNULOADER v3 ==\n");
	print("loader version %s, build-id %s\n", loader_version(), LOADER_BUILD_ID);
	print("CurrentEL=%x MIDR=%x MMFR0=%x CNTFRQ=%d image=%x\n", READ_SYSREG(CurrentEL) >> 2, READ_SYSREG(MIDR_EL1),
	    READ_SYSREG(ID_AA64MMFR0_EL1), READ_SYSREG(CNTFRQ_EL0), (uint64_t)(uintptr_t)&__ImageBase);

	PLAT = &platform_qemu_virt;
	if (EFI_ERROR(BS->locate_protocol(&gop_guid, NULL, (void **)&GOP)) || GOP->mode == NULL ||
	    GOP->mode->info == NULL || GOP->mode->fb_base == 0) {
		GOP = NULL;                     /* no display (QEMU without -device ramfb) */
#ifdef DIRECT_PHONE_PLAT
		/* A phone build selects annibale even without GOP (splash_region 0xfc800000+0x2b00000, P11 1156x2510). */
		PLAT = &platform_annibale;
		SCREEN.base = platform_annibale.fb_base;
		SCREEN.width = 1156;
		SCREEN.height = 2510;
		SCREEN.stride = 1156 * 4;
		print("display assumed at %x: LK splash region\n", SCREEN.base);
#endif
	} else {
		SCREEN.base = GOP->mode->fb_base;
		SCREEN.width = GOP->mode->info->width;
		SCREEN.height = GOP->mode->info->height;
		SCREEN.stride = GOP->mode->info->pixels_per_scanline * 4;
		for (unsigned i = 0; i < sizeof(platforms) / sizeof(platforms[0]); i++)
			if (platforms[i]->fb_base == SCREEN.base &&
                (platforms[i]->fb_height == 0 || platforms[i]->fb_height == SCREEN.height))
				PLAT = platforms[i];
#ifdef DIRECT_PHONE_PLAT
		/* built for one phone: a framebuffer none of the known ones matches is ours */
		if (PLAT == &platform_qemu_virt)
			PLAT = &platform_annibale;
#else
		if (PLAT == &platform_qemu_virt)
			ramfb_phone_screen();
#endif
		print("display %d x %d at %x\n", (uint64_t)SCREEN.width, (uint64_t)SCREEN.height, SCREEN.base);
	}
	print("platform %s\n", PLAT->name);
#ifdef SONGYUAN_STAGE1
    if(PLAT != &platform_songyuan) {
        print("songyuan: GOP identity mismatch; stage1 stopped\n");
        ST->rt->reset_system(0,0,0,NULL);return 0;
    }
    print("songyuan stage1: read-only USB; no storage, slot menu, kernel or MMIO drivers\n");
    set_result("idle",0,0);
    wdt_arm();
    if(usb_start()) { flush_log();for(;;) { wdt_pet();usb_poll_command(); } }
    ST->rt->reset_system(0,0,0,NULL);return 0;
#endif

#ifdef SONGYUAN_PORT
    if (PLAT != &platform_songyuan) { psci_reset_attempt(); return 0; }
    skip_ufs_arbitration = 1; /* no K90 controller MMIO or native handoff */
    install_exception_hook(); wdt_arm(); screen_quiet = 1;
    print("songyuan runtime: RAM payload, read-only storage, no slot maintenance\n");
    set_result("idle",0,0);
    if (usb_start()) { flush_log(); for (;;) { wdt_pet(); usb_poll_command(); } }
    psci_reset_attempt(); return 0;
#endif
	skip_ufs_arbitration = (PLAT == &platform_annibale); /* Native UFS driver owns controller setup on K90. */
	install_exception_hook();
	wdt_arm();
	screen_quiet = 1;
	int have_payload = parse_payload(&pi, 0);
	menu_kernel_version(pi.kernel, pi.kernel_size);   /* for the menu footer: unknown without a kernel */
	block_start();
	inspect_storage();
	menu_ios_title = menu_read_ios_title();
	slot_detect();
	/* Start USB peripheral before the boot menu so host tools can interrupt or attach at any time. */
	(void)usb_start();
	int menu_choice = nvram_fastboot_consume() ? MENU_CHOICE_FASTBOOT : ui_boot_menu();
	if (menu_choice == MENU_CHOICE_ANDROID) {
		const char *err = slot_set_active_other();
		if (!err) reboot();
		print("slot: Android boot failed: %s\n", err);
		set_result("android-slot-failed", 0, 0);
	}
	if (menu_choice != MENU_CHOICE_IOS) {
		if (menu_choice == MENU_CHOICE_FASTBOOT) slot_maintain_current();
		(void)menu_enter_fastboot();
		if (USB != NULL || usb_start()) {
			flush_log();
			usb_command_loop();
		}
	} else {
		slot_maintain_current();
	}

	/* One-shot mode: run the kernel that came with the image. When iOS shut down or restarted, do
	 * the same (a failed power-off ends in the fallback); else, with a computer on USB, fall back
	 * to Fastboot. */
	if (menu_choice == MENU_CHOICE_IOS && have_payload && !pi.usb_mode) {
		kernel_return_intent = 0;
		run_kernel(0, 0);
		if (kernel_return_intent == LOADER_INTENT_RESTART) {
			reboot();
		} else if (kernel_return_intent == LOADER_INTENT_POWEROFF) {
			int64_t status;

			flush_log();
			status = psci_call(PSCI_SYSTEM_OFF, 0, 0, 0);
			print("PSCI SYSTEM_OFF returned %d\n", (uint64_t)status);
			set_result("poweroff-failed", (uint64_t)status, 0);
		}
		/* The Fastboot fallback is there for a computer to read the staged kernel log. Only a
		 * cable that was in before the kernel started gives a working link: one plugged in while
		 * iOS runs, or after it returns, is never enumerated. With no computer, nobody can reach
		 * the fallback; restart into the boot menu instead of waiting out its two minutes. */
		if (!usb_connected) {
			print("boot fallback: no computer on USB: restarting\n");
			reboot();
		}
		boot_fallback_stay = kernel_return_intent == LOADER_INTENT_GESTURE;
		boot_fallback_enter();
	}
	if (USB != NULL || usb_start()) {
		if (!boot_fallback_active) (void)menu_enter_fastboot();
		usb_command_loop();
	}
	for (;;) {
		__asm__ volatile("wfe");
	}
	reboot();
	return 0;
}
