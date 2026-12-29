import re


def cdc_workspace(src):
    constants = (src / 'esb_ota.h').read_text() + '\n' + (src / 'receiver_ota_copy.h').read_text()
    definitions = re.findall(r'^#define (?:OTA_DATA_\w+|OTA_TX_RING_SIZE|RCV_OTA_FLASH_PAGE_SIZE)\s+[^\n]+',
                             constants, re.M)
    header = re.sub(r'^#include[^\n]*', '', (src / 'ota_workspace.h').read_text(), flags=re.M)
    return '\n'.join(definitions) + '\n' + header + r'''
union ota_workspace ota_workspace;
struct k_work_sync { int unused; };
static void (*cancel_hook)(void);
static unsigned sync_cancels;
static bool k_work_cancel_delayable_sync(struct k_work_delayable *work, struct k_work_sync *sync)
{
    assert(!irq_depth);
    sync_cancels++;
    bool queued = work->queued;
    if (cancel_hook) cancel_hook();
    work->queued = false;
    return queued;
}
'''
