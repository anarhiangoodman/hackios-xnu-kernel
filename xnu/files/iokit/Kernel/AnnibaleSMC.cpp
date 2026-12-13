/* A minimal "AppleSMC" service for a platform with no System Management Controller.
 *
 * iOS daemons take the AppleSMC service for granted: batteryintelligenced reads its
 * key table through the user client and crashes building a dictionary when the
 * lookup misses (IOServiceGetMatchingService(IOServiceMatching("AppleSMC")) returns
 * 0, its smcKeys property stays nil, and @{@"smcData": nil} is an
 * NSInvalidArgumentException -- 37 useraborts in one boot of
 * kernel-12377-say16-ubo15). IOServiceMatching is a class match, so the service
 * class below is named AppleSMC. Its user client answers every key query with
 * kSMCKeyNotFound: an empty but valid key table. Callers that handle a missing
 * SMC key then see the same result as on hardware whose SMC lacks that key.
 *
 * The status byte lives at offset 0x28 of the 0xA8-byte SMCParamStruct this
 * protocol uses; 0x84 is kSMCKeyNotFound. Method selectors follow AppleSMCFamily's
 * user client: 0 is the open handshake, 1 is close, 2 is the struct call that
 * carries every key op. Index enumeration ends with 0xb8: on 23G90
 * SMCGetKeyFromIndex maps this to -4, the Powerlog enumeration terminator.
 * Returning 0x84 there maps to -3 and leaves the caller enumerating forever.
 */

#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/OSByteOrder.h>
#include <sys/sysctl.h>

#define ANN_SMC_STRUCT_SIZE  0xA8
#define ANN_SMC_STATUS_OFF   0x28
#define ANN_SMC_KEY_NOTFOUND 0x84
#define ANN_SMC_INDEX_END    0xB8
#define ANN_SMC_COMMAND_OFF 0x2A

static uint8_t
ann_smc_empty_status(uint8_t command)
{
	return command == 8 ? ANN_SMC_INDEX_END : ANN_SMC_KEY_NOTFOUND;
}

/* Live protocol counters, not a per-request console flood. The first candidate
 * did not eliminate Powerlog CPU usage; distinguish malformed calls, commands
 * and the exact termination response before changing the protocol again. */
static uint32_t smcCalls, smcMalformed, smcIndices, smcMissing;
static uint32_t smcLastSelector, smcLastCommand, smcInputBytes, smcOutputBytes;
SYSCTL_DECL(_kern_annibale);
static int smcReport SYSCTL_HANDLER_ARGS
{
    (void)oidp;(void)arg1;(void)arg2;
    char text[256];
    int n=snprintf(text,sizeof(text),"calls=%u malformed=%u index_end=%u missing=%u selector=%u command=%u in=%u out=%u",
        smcCalls,smcMalformed,smcIndices,smcMissing,smcLastSelector,smcLastCommand,smcInputBytes,smcOutputBytes);
    return SYSCTL_OUT(req,text,(size_t)n+1);
}
SYSCTL_PROC(_kern_annibale,OID_AUTO,smc_protocol,CTLTYPE_STRING|CTLFLAG_RD|CTLFLAG_LOCKED,
    NULL,0,smcReport,"A","Empty SMC protocol diagnostics; no sensor data");

class AppleSMCUserClient : public IOUserClient
{
	OSDeclareDefaultStructors(AppleSMCUserClient);
public:
	virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments * args,
	    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSMCUserClient, IOUserClient);

IOReturn
AppleSMCUserClient::externalMethod(uint32_t selector, IOExternalMethodArguments * args,
    IOExternalMethodDispatch * dispatch, OSObject * target, void * reference)
{
	(void)dispatch; (void)target; (void)reference;
    __atomic_fetch_add(&smcCalls,1u,__ATOMIC_RELAXED);
    smcLastSelector=selector;smcInputBytes=(uint32_t)args->structureInputSize;
    smcOutputBytes=(uint32_t)args->structureOutputSize;
	switch (selector) {
	case 0: /* kSMCUserClientOpen */
	case 1: /* kSMCUserClientClose */
		return kIOReturnSuccess;
	case 2: /* kSMCHandleYPCEvent: the 0xA8-byte SMCParamStruct call */
		if (args->structureInput == NULL || args->structureOutput == NULL ||
		    args->structureInputSize != ANN_SMC_STRUCT_SIZE ||
		    args->structureOutputSize < ANN_SMC_STRUCT_SIZE) {
			__atomic_fetch_add(&smcMalformed,1u,__ATOMIC_RELAXED);
			return kIOReturnBadArgument;
		}
		smcLastCommand=((const uint8_t *)args->structureInput)[ANN_SMC_COMMAND_OFF];
        if (smcLastCommand==8) __atomic_fetch_add(&smcIndices,1u,__ATOMIC_RELAXED);
        else __atomic_fetch_add(&smcMissing,1u,__ATOMIC_RELAXED);
		memcpy(args->structureOutput, args->structureInput, ANN_SMC_STRUCT_SIZE);
		((uint8_t *)args->structureOutput)[ANN_SMC_STATUS_OFF] =
		    ann_smc_empty_status(((const uint8_t *)args->structureInput)[ANN_SMC_COMMAND_OFF]);
		args->structureOutputSize = ANN_SMC_STRUCT_SIZE;
		return kIOReturnSuccess;
	default:
		return kIOReturnUnsupported;
	}
}

class AppleSMC : public IOService
{
	OSDeclareDefaultStructors(AppleSMC);
public:
	virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

OSDefineMetaClassAndStructors(AppleSMC, IOService);

bool
AppleSMC::start(IOService * provider)
{
	if (!IOService::start(provider)) {
		return false;
	}
	if (!setProperty(kIOUserClientClassKey, "AppleSMCUserClient")) {
		return false;
	}
	setName("AppleSMC");
	registerService(kIOServiceSynchronous);
	return true;
}

extern "C" bool AnnibaleSMCStart(void);

bool
AnnibaleSMCStart(void)
{
	IOPlatformExpert * provider = IOService::getPlatform();
	if (provider == NULL) {
		return false;
	}
	AppleSMC * smc = new AppleSMC;
	if (smc == NULL || !smc->init() || !smc->attach(provider) || !smc->start(provider)) {
		if (smc != NULL) {
			smc->release();
		}
		return false;
	}
	return true;
}
