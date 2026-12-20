#include "camera_mlx90640.h"
#include <cmath>


uint8_t MLX90640_address = 0x33;  // Default 7-bit unshifted address of the MLX90640.
#define TA_SHIFT \
    8  // Default shift for MLX90640 in open air.

#define COLS   32
#define ROWS   24

// Only touched by the acquisition task (and by setup() before the task starts).
float pixels[COLS * ROWS];
float calibrationSum[COLS * ROWS];
paramsMLX90640 mlx90640;

static const char * TAG = "MLX90640" ;

// Acquisition task settings
static const uint32_t TASK_STACK_SIZE = 16384;   // bytes; detection uses several 768-element buffers
static const UBaseType_t TASK_PRIORITY = 1;      // same as the Arduino loop task: they time-slice
static const uint32_t DATA_READY_POLL_MS = 5;
static const uint32_t DATA_READY_TIMEOUT_MS = 1000;
static const int MAX_CONSECUTIVE_ERRORS = 5;
static const uint32_t STALE_WARNING_AFTER_MS = 5000;

namespace esphome{
namespace mlx90640_app{

MLX90640::MLX90640() {

}

void MLX90640::start_calibration() {
    if (!data_valid_.load()) {
        ESP_LOGW(TAG, "Cannot start calibration - sensor data not valid");
        return;
    }

    ESP_LOGI(TAG, "Starting background model calibration...");
    calibration_requested_ = true;
}

void MLX90640::setup(){
        ESP_LOGI(TAG, "SDA PIN %d ", this->sda_);
        ESP_LOGI(TAG, "SCL PIN %d ", this->scl_);
        ESP_LOGI(TAG, "I2C Frequency %d",  this->frequency_);
        ESP_LOGI(TAG, "Address %d ", this->addr_);
        MLX90640_address = this->addr_ ;
        Wire.begin((int)this->sda_, (int)this->scl_, (uint32_t)this->frequency_);
        Wire.setClock(this->frequency_);
        MLX90640_I2CInit(&Wire);

        // Configure occupancy detector
        {
            ESP_LOGI(TAG, "Occupancy detection enabled");
            ESP_LOGI(TAG, "Temperature difference threshold: %.2f°C", temp_diff_threshold_);
            ESP_LOGI(TAG, "Blob size threshold: %d pixels", blob_size_threshold_);
            ESP_LOGI(TAG, "Human temperature difference range: %.2f-%.2f°C",
                        human_temp_diff_min_, human_temp_diff_max_);

            // Create the appropriate detector based on the configured algorithm type
            OccupancyDetectorType detector_type = OccupancyDetectorType::BASELINE;

            if (algorithm_type_ == "knn") {
                detector_type = OccupancyDetectorType::KNN;
                ESP_LOGI(TAG, "Using KNN-based occupancy detection algorithm");
            } else {
                ESP_LOGI(TAG, "Using baseline occupancy detection algorithm");
            }

            // Create detector using factory
            occupancy_detector_ = OccupancyDetectorFactory::createDetector(detector_type);

            // Configure common parameters
            occupancy_detector_->setBlobSizeThreshold(blob_size_threshold_);
            occupancy_detector_->setHumanTempDiffRange(human_temp_diff_min_, human_temp_diff_max_);
            occupancy_detector_->setExitDebounceFrames(exit_debounce_frames_);

            // Configure algorithm-specific parameters if needed
            if (detector_type == OccupancyDetectorType::BASELINE) {
                BaselineOccupancyDetector* baseline_detector = static_cast<BaselineOccupancyDetector*>(occupancy_detector_.get());
                if (baseline_detector) {
                    baseline_detector->setTempDiffThreshold(temp_diff_threshold_);
                    baseline_detector->setBlobProximityThreshold(blob_proximity_threshold_);
                    baseline_detector->setSpatialSmoothing(spatial_smoothing_);
                }
            } else if (detector_type == OccupancyDetectorType::KNN) {
                KnnOccupancyDetector* knn_detector = static_cast<KnnOccupancyDetector*>(occupancy_detector_.get());
                if (knn_detector) {
                    knn_detector->setDistThreshold(temp_diff_threshold_);
                    knn_detector->setBlobProximityThreshold(blob_proximity_threshold_);
                    knn_detector->setK(3);
                    knn_detector->setHistorySize(10);
                    knn_detector->setLearningRate(0.1f);
                }
            }

            ESP_LOGI(TAG, "Exit debounce frames: %d", exit_debounce_frames_);
            ESP_LOGI(TAG, "Blob proximity threshold: %d pixels", blob_proximity_threshold_);
            ESP_LOGI(TAG, "Spatial smoothing: %s", spatial_smoothing_ ? "on" : "off");
            if (max_occupied_time_ms_ > 0) {
                ESP_LOGI(TAG, "Recalibrate after %u s of continuous occupancy",
                         (unsigned) (max_occupied_time_ms_ / 1000));
            }
            ESP_LOGI(TAG, "Calibration will start after first valid readings");
        }

        // Start the acquisition task. Everything that talks to the sensor or the
        // detector from here on runs in that task.
        result_queue_ = xQueueCreate(8, sizeof(FrameResult));
        if (result_queue_ == nullptr) {
            ESP_LOGE(TAG, "Failed to create result queue");
            this->mark_failed();
            return;
        }
        last_result_ms_ = millis();
        if (xTaskCreate(&MLX90640::acquisition_task_, "mlx90640", TASK_STACK_SIZE, this,
                        TASK_PRIORITY, &task_handle_) != pdPASS) {
            ESP_LOGE(TAG, "Failed to start acquisition task");
            this->mark_failed();
            return;
        }
}

// Initialise the sensor: read calibration EEPROM, extract parameters, set refresh rate.
// Runs in the acquisition task; retried until it succeeds.
bool MLX90640::init_sensor_() {
    if (!MLX90640_isConnected(MLX90640_address)) {
        ESP_LOGE(TAG, "The sensor is not connected");
        return false;
    }

    uint16_t eeMLX90640[832];
    if (MLX90640_DumpEE(MLX90640_address, eeMLX90640) != 0) {
        ESP_LOGE(TAG, "Failed to load system parameters");
        return false;
    }
    if (MLX90640_ExtractParameters(eeMLX90640, &mlx90640) != 0) {
        // Non-fatal (e.g. a few broken pixels are reported here); keep going as before.
        ESP_LOGE(TAG, "Parameter extraction failed");
    }

    // Refresh rate codes: 0x00 0.5Hz, 0x01 1Hz, 0x02 2Hz, 0x03 4Hz,
    // 0x04 8Hz (OK), 0x05 16Hz (OK), 0x06 32Hz (fails), 0x07 64Hz
    if (this->refresh_rate_ == 0x04) {
        MLX90640_SetRefreshRate(MLX90640_address, 0x04);
        ESP_LOGI(TAG, "Refresh rate set to 8Hz ");
    } else if (this->refresh_rate_ == 0x05) {
        MLX90640_SetRefreshRate(MLX90640_address, 0x05);
        ESP_LOGI(TAG, "Refresh rate set to 16Hz ");
    } else {
        if (this->refresh_rate_ != -1) {
            ESP_LOGI(TAG, "Refresh rate Not Valid ");
        }
        MLX90640_SetRefreshRate(MLX90640_address, 0x05);
        ESP_LOGI(TAG, "Refresh rate set to 16Hz ");
    }

    ESP_LOGI(TAG, "Sensor initialised");
    return true;
}

void MLX90640::acquisition_task_(void *arg) {
    static_cast<MLX90640 *>(arg)->run_acquisition_();
}

void MLX90640::run_acquisition_() {
    int consecutive_errors = 0;
    for (;;) {
        if (!sensor_ready_) {
            sensor_ready_ = init_sensor_();
            if (!sensor_ready_) {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
        }

        uint32_t busy_ms = 0;
        if (!read_frame_(busy_ms)) {
            if (++consecutive_errors >= MAX_CONSECUTIVE_ERRORS) {
                ESP_LOGW(TAG, "%d consecutive read errors, re-initialising sensor", consecutive_errors);
                sensor_ready_ = false;
                consecutive_errors = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        consecutive_errors = 0;

        FrameResult result;
        uint32_t start = millis();
        process_frame_(result);
        result.processing_ms = busy_ms + (millis() - start);

        // Never block here: if the main loop is not keeping up, drop the frame.
        xQueueSend(result_queue_, &result, 0);
    }
}

// Poll the status register until a new sub-page is available, sleeping between polls
// so the CPU is free for the main loop and WiFi.
bool MLX90640::wait_for_data_ready_(uint32_t timeout_ms) {
    uint32_t start = millis();
    for (;;) {
        uint16_t status_register;
        if (MLX90640_I2CRead(MLX90640_address, MLX90640_STATUS_REG, 1, &status_register) != 0) {
            ESP_LOGW(TAG, "Failed to read status register");
            return false;
        }
        if (MLX90640_GET_DATA_READY(status_register)) {
            return true;
        }
        if (millis() - start > timeout_ms) {
            ESP_LOGW(TAG, "Timed out waiting for sensor data");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(DATA_READY_POLL_MS));
    }
}

// Read both sub-pages (chess pattern) into `pixels`. `busy_ms` gets the time spent
// reading and computing, excluding the time spent waiting for the sensor.
bool MLX90640::read_frame_(uint32_t &busy_ms) {
    for (int subpage = 0; subpage < 2; subpage++) {
        if (!wait_for_data_ready_(DATA_READY_TIMEOUT_MS)) {
            return false;
        }
        uint32_t start = millis();

        uint16_t mlx90640Frame[834];
        int status = MLX90640_GetFrameData(MLX90640_address, mlx90640Frame);
        if (status < 0) {
            ESP_LOGE(TAG, "GetFrame Error: %d", status);
            return false;
        }

        float Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);
        float tr = Ta - TA_SHIFT;  // Reflected temperature based on the sensor ambient temperature
        float emissivity = 0.95;
        MLX90640_CalculateTo(mlx90640Frame, &mlx90640, emissivity, tr, pixels);

        // Measurement mode comes from the control register captured with the frame
        int mode = (mlx90640Frame[832] & MLX90640_CTRL_MEAS_MODE_MASK) >> MLX90640_CTRL_MEAS_MODE_SHIFT;
        MLX90640_BadPixelsCorrection((&mlx90640)->brokenPixels, pixels, mode, &mlx90640);

        busy_ms += millis() - start;
    }
    return true;
}

void MLX90640::filter_outlier_pixel(float *pixels_ , int pixel_size , float level){
    for(int i=1 ; i<pixel_size -1 ; i++){
        if(fabsf(pixels_[i]-pixels_[i-1])>= level && fabsf(pixels_[i]-pixels_[i+1])>= level ){
            pixels_[i] = (pixels_[i-1] + pixels_[i+1])/2.0f ;
        }
    }
    // Check the zero index pixel
    if(fabsf(pixels_[0]-pixels_[1])>=level && fabsf(pixels_[0]-pixels_[2])>=level){
        pixels_[0] = (pixels_[1] +pixels_[2])/2.0f ;
    }
    // Check the last index pixel
    if(fabsf(pixels_[pixel_size-1]-pixels_[pixel_size-2])>=level && fabsf(pixels_[pixel_size-1]-pixels_[pixel_size-3])>=level){
        pixels_[pixel_size-1] = (pixels_[pixel_size-2] +pixels_[pixel_size-3])/2.0f ;
    }
}

// Runs in the acquisition task: filter, calibrate or detect.
void MLX90640::process_frame_(FrameResult &result) {
    filter_outlier_pixel(pixels, COLS * ROWS, this->filter_level_);
    data_valid_ = true;

    if (occupancy_sensor_ == nullptr || occupancy_detector_ == nullptr) {
        return;
    }

    if (calibration_requested_.exchange(false)) {
        is_calibrating_ = true;
        current_calibration_frame_ = 0;
    }

    if (is_calibrating_) {
        // Calibration mode - average calibration_frames frames into the background model
        ESP_LOGD(TAG, "Calibration: collecting frame %d of %d",
                 current_calibration_frame_ + 1, calibration_frames_);
        for (int i = 0; i < COLS * ROWS; i++) {
            calibrationSum[i] = (current_calibration_frame_ == 0) ? pixels[i] : calibrationSum[i] + pixels[i];
        }
        current_calibration_frame_++;
        if (current_calibration_frame_ >= calibration_frames_) {
            for (int i = 0; i < COLS * ROWS; i++) {
                calibrationSum[i] /= current_calibration_frame_;
            }
            occupancy_detector_->calibrateBackground(calibrationSum);
            ESP_LOGI(TAG, "Background calibration complete (%d frames averaged)", current_calibration_frame_);
            is_calibrating_ = false;
            occupied_since_ms_ = 0;
            result.calibration_complete = true;
        }
        return;
    }

    if (!occupancy_detector_->isBackgroundCalibrated()) {
        // Start calibration on first valid reading
        ESP_LOGI(TAG, "Starting initial background calibration");
        is_calibrating_ = true;
        current_calibration_frame_ = 0;
        return;
    }

    OccupancyDetectionStatus status = occupancy_detector_->detectOccupancy(pixels);
    result.detected = true;

    // Failsafe: a static warm object, or a person who was in the room when the
    // background was calibrated, never gets learned into the background and would
    // hold "occupied" forever. Recalibrate after max_occupied_time of continuous
    // occupancy.
    if (status.isOccupied) {
        uint32_t now = millis();
        if (occupied_since_ms_ == 0) {
            occupied_since_ms_ = now;
        } else if (max_occupied_time_ms_ > 0 && now - occupied_since_ms_ > max_occupied_time_ms_) {
            ESP_LOGW(TAG, "Occupied continuously for %u s - recalibrating background",
                     (unsigned) ((now - occupied_since_ms_) / 1000));
            is_calibrating_ = true;
            current_calibration_frame_ = 0;
            occupied_since_ms_ = 0;
        }
    } else {
        occupied_since_ms_ = 0;
    }
    result.is_occupied = status.isOccupied;
    result.blob_size = status.blobSize;
    result.temp_diff = status.averageTemperatureDifference;

    ESP_LOGD(TAG, "Occupancy state: %s, Blob size: %d, Temp diff: %.2f",
             status.isOccupied ? "OCCUPIED" : "NOT OCCUPIED",
             status.blobSize, status.averageTemperatureDifference);
}

// Main loop: publish whatever the acquisition task produced.
void MLX90640::loop() {
    if (result_queue_ == nullptr) {
        return;
    }
    FrameResult result;
    while (xQueueReceive(result_queue_, &result, 0) == pdTRUE) {
        handle_result_(result);
    }
}

void MLX90640::handle_result_(const FrameResult &result) {
    last_result_ms_ = millis();

    if (result.calibration_complete && occupancy_sensor_ != nullptr) {
        // Set initial state to not occupied
        occupancy_sensor_->publish_state(false);
        previous_occupancy_state_ = false;
    }

    if (result.detected && occupancy_sensor_ != nullptr) {
        occupancy_sensor_->publish_state(result.is_occupied);

        // Publish monitoring sensors if enabled and defined
        if (enable_monitoring_) {
            if (blob_size_sensor_ != nullptr) {
                blob_size_sensor_->publish_state(result.blob_size);
            }
            if (temp_diff_sensor_ != nullptr) {
                temp_diff_sensor_->publish_state(result.temp_diff);
            }

            // When transitioning from not occupied to occupied, update blob details text sensor
            if (result.is_occupied && !previous_occupancy_state_ && blob_details_sensor_ != nullptr) {
                char details[128];
                snprintf(details, sizeof(details), "Blob Size: %d px, Temp Diff: %.2f°C",
                         result.blob_size, result.temp_diff);
                blob_details_sensor_->publish_state(details);
                ESP_LOGI(TAG, "Occupancy detected: %s", details);

                // Reset the non-occupied blob tracking when occupancy is detected
                largest_non_occupied_blob_size_ = 0;
                largest_non_occupied_temp_diff_ = 0.0f;

                // Publish empty state to indicate reset
                if (non_occupied_blob_details_sensor_ != nullptr) {
                    non_occupied_blob_details_sensor_->publish_state("Reset");
                }
            }

            // Track the largest non-occupied blob when no occupancy is detected
            if (!result.is_occupied && result.blob_size > 0) {
                if (result.blob_size > largest_non_occupied_blob_size_ ||
                    (result.blob_size == largest_non_occupied_blob_size_ &&
                     result.temp_diff > largest_non_occupied_temp_diff_)) {

                    largest_non_occupied_blob_size_ = result.blob_size;
                    largest_non_occupied_temp_diff_ = result.temp_diff;

                    if (non_occupied_blob_details_sensor_ != nullptr) {
                        char details[128];
                        snprintf(details, sizeof(details), "Largest Non-Occupied Blob: %d px, Temp Diff: %.2f°C",
                                 largest_non_occupied_blob_size_, largest_non_occupied_temp_diff_);
                        non_occupied_blob_details_sensor_->publish_state(details);
                        ESP_LOGD(TAG, "Updated largest non-occupied blob: %s", details);
                    }
                }
            }

            previous_occupancy_state_ = result.is_occupied;
        }
    }

    // Per-frame processing time (reading + computing, not waiting for the sensor)
    if (enable_monitoring_ && loop_duration_sensor_ != nullptr) {
        loop_duration_sensor_->publish_state(result.processing_ms);
    }
}

// Frames are paced by the sensor's refresh rate, not by update_interval. update() only
// watches for a stalled acquisition task.
void MLX90640::update()
{
    uint32_t now = millis();
    uint32_t since_last = now - last_result_ms_;
    if (since_last > STALE_WARNING_AFTER_MS && now - last_stale_warning_ms_ > 60000) {
        ESP_LOGW(TAG, "No thermal frames for %u s", (unsigned) (since_last / 1000));
        last_stale_warning_ms_ = now;
    }
}

}  // namespace
}  // namespace
