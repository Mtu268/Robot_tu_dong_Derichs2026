#include <Preferences.h>
#include <nvs_flash.h>
#include "config/global_sync.h"

// ------------------------------------------------------------
// KHỞI TẠO BẢNG GIÁ TRỊ MẶC ĐỊNH CHO TẤT CẢ CÁC CHƯƠNG TRÌNH
// (Khớp 100% với các hình ảnh bảng thông số trong Google Sheets)
// ------------------------------------------------------------
static void initDefaultSteps() {
  // 1. Program 1: Chuong Trinh Chuan (18 Steps)
  const TestStepConfig defaultChuan[18] = {
    {200, 2.8f}, // Step 1
    {180, 1.7f}, // Step 2
    {200, 4.0f}, // Step 3
    {70,  5.0f}, // Step 4
    {100,  4.0f}, // Step 5
    {100,  4.0f}, // Step 6
    {100, 4.0f}, // Step 7
    {100, 3.0f}, // Step 8
    {100,  4.0f}, // Step 9
    {80,  1.0f}, // Step 10
    {200, 5.5f}, // Step 11
    {70,  5.0f}, // Step 12
    {100,  5.0f}, // Step 13
    {100, 3.0f}, // Step 14
    {100,  4.0f}, // Step 15
    {100,  4.0f}, // Step 16
    {100,  4.0f}, // Step 17
    {60,  2.0f}  // Step 18
  };
  memcpy(chuanSteps, defaultChuan, sizeof(defaultChuan));

  // 2. Program 2: Danh Nhanh Thang Nhanh (16 Steps) - Matches Image 1
  const TestStepConfig defaultDanhNhanh[16] = {
    {200, 2.8f}, // Step 1
    {180, 1.7f}, // Step 2
    {200, 4.0f}, // Step 3
    {70,  5.0f}, // Step 4
    {100,  4.0f}, // Step 5
    {100,  4.0f}, // Step 6
    {100,  4.0f}, // Step 7
    {80,  1.0f}, // Step 8
    {200, 5.5f}, // Step 9
    {70,  5.0f}, // Step 10
    {100,  5.0f}, // Step 11
    {100, 3.0f}, // Step 12
    {100,  4.0f}, // Step 13
    {100,  4.0f}, // Step 14
    {100,  4.0f}, // Step 15
    {60,  2.0f}  // Step 16
  };
  memcpy(danhNhanhSteps, defaultDanhNhanh, sizeof(defaultDanhNhanh));

  // 3. Program 3: Khoi Dong Lai (10 Steps) - Matches Image 2
  const TestStepConfig defaultKhoiDong[10] = {
    {200, 2.8f}, // Step 1
    {180, 1.7f}, // Step 2
    {200, 4.0f}, // Step 3
    {70,  5.0f}, // Step 4
    {100,  5.0f}, // Step 5
    {100, 3.0f}, // Step 6
    {100,  4.0f}, // Step 7
    {100,  4.0f}, // Step 8
    {100,  4.0f}, // Step 9
    {60,  2.0f}  // Step 10
  };
  memcpy(khoiDongSteps, defaultKhoiDong, sizeof(defaultKhoiDong));
}

// ------------------------------------------------------------
// GHI LƯU TẤT CẢ THAM SỐ VÀ GÁN NÚT BẤM VÀO FLASH NVS
// ------------------------------------------------------------
void saveParams() {
  Preferences prefs;
  
  // Open NVS namespace "robot_cfg" in Read-Write mode (false)
  if (prefs.begin("robot_cfg", false)) {
    // 1. Save main system parameters struct
    prefs.putBytes("params", &params, sizeof(RobotParams));

    // 2. Save Chuong Trinh Chuan (18 steps)
    prefs.putBytes("chuan", chuanSteps, sizeof(chuanSteps));

    // 3. Save Danh Nhanh Thang Nhanh (16 steps)
    prefs.putBytes("dn", danhNhanhSteps, sizeof(danhNhanhSteps));

    // 4. Save Khoi Dong Lai (10 steps)
    prefs.putBytes("kd", khoiDongSteps, sizeof(khoiDongSteps));

    // 5. Save Button assignments (C1, C2, C3, C4)
    int btns[4] = {btnC1_target, btnC2_target, btnC3_target, btnC4_target};
    prefs.putBytes("btns", btns, sizeof(btns));

    prefs.end();
    Serial.println(F("[NVS_STORAGE] All Params, Steps & Button Assignments saved to Flash successfully!"));
  } else {
    Serial.println(F("[NVS_STORAGE] ERROR: Failed to open NVS Flash for writing!"));
  }
}

// ------------------------------------------------------------
// ĐỌC VÀ KHÔI PHỤC TẤT CẢ THAM SỐ VÀ GÁN NÚT TỪ FLASH NVS
// ------------------------------------------------------------
void loadParams() {
  // Always initialize default baseline in RAM first
  initDefaultSteps();
  btnC1_target = 0;
  btnC2_target = 1;
  btnC3_target = 2;
  btnC4_target = 3;

  // Safe NVS Flash Initialization once on system boot
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }

  bool needSave = false;
  Preferences prefs;
  
  // Open NVS namespace "robot_cfg" in RW mode (false)
  if (prefs.begin("robot_cfg", false)) {
    // 1. Load main system parameters struct
    size_t lenParams = prefs.getBytesLength("params");
    if (lenParams == sizeof(RobotParams)) {
      prefs.getBytes("params", &params, sizeof(RobotParams));
      Serial.println(F("[NVS_STORAGE] Robot params loaded successfully."));
    } else {
      Serial.println(F("[NVS_STORAGE] Params missing or size mismatch -> Saving current params..."));
      needSave = true;
    }

    // 2. Load Chuong Trinh Chuan (18 steps)
    size_t lenChuan = prefs.getBytesLength("chuan");
    if (lenChuan == sizeof(chuanSteps)) {
      prefs.getBytes("chuan", chuanSteps, sizeof(chuanSteps));
      Serial.println(F("[NVS_STORAGE] Chuan steps loaded successfully."));
    } else {
      Serial.println(F("[NVS_STORAGE] Chuan steps missing -> Saving default Chuan steps..."));
      needSave = true;
    }

    // 3. Load Danh Nhanh Thang Nhanh (16 steps)
    size_t lenDn = prefs.getBytesLength("dn");
    if (lenDn == sizeof(danhNhanhSteps)) {
      prefs.getBytes("dn", danhNhanhSteps, sizeof(danhNhanhSteps));
      Serial.println(F("[NVS_STORAGE] Danh Nhanh steps loaded successfully."));
    } else {
      Serial.println(F("[NVS_STORAGE] Danh Nhanh steps missing -> Saving default Danh Nhanh steps..."));
      needSave = true;
    }

    // 4. Load Khoi Dong Lai (10 steps)
    size_t lenKd = prefs.getBytesLength("kd");
    if (lenKd == sizeof(khoiDongSteps)) {
      prefs.getBytes("kd", khoiDongSteps, sizeof(khoiDongSteps));
      Serial.println(F("[NVS_STORAGE] Khoi Dong steps loaded successfully."));
    } else {
      Serial.println(F("[NVS_STORAGE] Khoi Dong steps missing -> Saving default Khoi Dong steps..."));
      needSave = true;
    }

    // 5. Load Button assignments
    int btns[4];
    size_t lenBtns = prefs.getBytesLength("btns");
    if (lenBtns == sizeof(btns)) {
      prefs.getBytes("btns", btns, sizeof(btns));
      btnC1_target = btns[0];
      btnC2_target = btns[1];
      btnC3_target = btns[2];
      btnC4_target = btns[3];
      Serial.println(F("[NVS_STORAGE] Button assignments loaded successfully."));
    } else {
      Serial.println(F("[NVS_STORAGE] Button assignments missing -> Saving defaults..."));
      needSave = true;
    }

    prefs.end();

    // If any structural unit was missing, perform an atomic save for missing parts
    if (needSave) {
      saveParams();
    }
  } else {
    Serial.println(F("[NVS_STORAGE] NVS Open Error -> Initializing defaults and saving..."));
    saveParams();
  }
}