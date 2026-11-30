static bool crc_settings_case(const char *name) {
    unsigned failure;
    if(!strcmp(name,"crc_settings_first")) failure=1;
    else if(!strcmp(name,"crc_settings_later")) failure=3;
    else if(!strcmp(name,"crc_settings_ok")) failure=0;
    else if(!strcmp(name,"crc_settings_mismatch")) failure=0;
    else if(!strcmp(name,"crc_settings_read_error")) failure=0;
    else return false;
#if TEST_UF2
    bool mismatch=!strcmp(name,"crc_settings_mismatch");
    bool settings_error=!strcmp(name,"crc_settings_read_error");
    assert(MODEL_SETTINGS_ADDR==RCV_OTA_BOOTLOADER_SETTINGS_ADDR);
    uint8_t *settings=flash_memory+RCV_OTA_BOOTLOADER_SETTINGS_ADDR;
    seed_settings();
    memset(flash_memory+RCV_OTA_FLASH_BASE,0x42,RCV_OTA_FLASH_PAGE_SIZE);
    begin_with_crc(521,mismatch?0xdcb55bd0:0xdcb55bd1);
    assert(rcv_ota.state==RCV_OTA_READY);
    uint8_t image[521];
    for(size_t i=0;i<512;i++) image[i]=(uint8_t)i;
    memcpy(image+512,"123456789",9);
    for(uint16_t seq=0;seq<9;seq++) {
        uint8_t report[64]={HID_OTA_DATA,RECEIVER_OTA_ID};
        sys_put_be16(seq,report+2);
        size_t offset=(size_t)seq*60;
        memcpy(report+4,image+offset,MIN(sizeof(image)-offset,60));
        receiver_ota_process_hid(report,sizeof(report));
    }
    fail_read_call=failure;
    prepared_app_crc16=0xa5a5;
    command(HID_OTA_VERIFY);
    wait_writer_idle();
    assert(reads==(failure?failure:3));
    if(failure || mismatch) {
        uint8_t status=failure?OTA_STATUS_FLASH_ERROR:OTA_STATUS_VERIFY_FAIL;
        assert(rcv_ota.state==RCV_OTA_ERROR);
        command(HID_OTA_ACTIVATE);
        assert(rcv_ota.error_code==status);
        assert(last_status[0]==HID_OTA_STATUS && last_status[1]==RECEIVER_OTA_ID);
        assert(last_status[2]==status);
        assert(command_puts[WRITER_CMD_ACTIVATE]==0 && copies==0 && reboots==0);
        assert(prepared_app_crc16==0xa5a5);
        assert(!memcmp(settings,initial_settings,sizeof(initial_settings)) && !settings_writes);
    } else {
        assert(last_status[2]==OTA_STATUS_VERIFY_OK);
        assert(prepared_app_crc16==0x8944);
        if(settings_error) fail_read_call=reads+1;
        command(HID_OTA_ACTIVATE);
        wait_for_exit();
        assert(reads==4 && reboots==0);
        assert(last_read_addr==RCV_OTA_BOOTLOADER_SETTINGS_ADDR && last_read_size==28);
        assert(esb_radio_tracker_ota_begin()==-EBUSY && !radio_owned);
        if(settings_error) {
            assert(rcv_ota.state==RCV_OTA_ERROR && last_status[2]==OTA_STATUS_FLASH_ERROR);
            assert(!copies && !settings_erases && !settings_writes);
            assert(flash_memory[RCV_OTA_FLASH_BASE]==0x42);
            assert(!memcmp(settings,initial_settings,sizeof(initial_settings)));
        } else {
            assert(ota_workspace.pages[0].words[0]==0x89440001);
            assert(copies==1);
            assert_settings(0x89440001,521);
            assert_settings_marker_last(1);
            assert(!memcmp(flash_memory+RCV_OTA_FLASH_BASE,image,sizeof(image)));
            assert(flash_memory[RCV_OTA_FLASH_BASE+sizeof(image)]==0xff);
        }
    }
    command(HID_OTA_ABORT);
    assert(rcv_ota_writer_thread.joined);
    printf("PASS %s uf2=%d\n",name,TEST_UF2);
    return true;
#else
    (void)failure;
    abort();
#endif
}
