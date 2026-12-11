#include "esp_wake_word.h"
#include <esp_log.h>
#include <esp_timer.h>


#define TAG "EspWakeWord"

EspWakeWord::EspWakeWord() {
}

EspWakeWord::~EspWakeWord() {
    if (wakenet_data_ != nullptr) {
        wakenet_iface_->destroy(wakenet_data_);
    }
    if (owns_models_ && wakenet_model_ != nullptr) {
        esp_srmodel_deinit(wakenet_model_);
    }
}

bool EspWakeWord::Initialize(AudioCodec* codec, srmodel_list_t* models_list) {
    codec_ = codec;

    if (models_list == nullptr) {
        wakenet_model_ = esp_srmodel_init("model");
        owns_models_ = wakenet_model_ != nullptr;
    } else {
        wakenet_model_ = models_list;
    }

    if (wakenet_model_ == nullptr || wakenet_model_->num == -1) {
        ESP_LOGE(TAG, "Failed to initialize wakenet model");
        return false;
    }
    if (wakenet_model_->num == 0) {
        ESP_LOGE(TAG, "No model found");
        return false;
    }
    char *model_name = esp_srmodel_filter(wakenet_model_, ESP_WN_PREFIX, nullptr);
    if (model_name == nullptr) {
        ESP_LOGE(TAG, "No WakeNet model found");
        return false;
    }
    wakenet_iface_ = (esp_wn_iface_t*)esp_wn_handle_from_name(model_name);
    if (wakenet_iface_ == nullptr) {
        ESP_LOGE(TAG, "No WakeNet interface found for %s", model_name);
        return false;
    }
    // DIAG 分支：DET_MODE_90 + 阈值压到 0.40（接口下限），用于判定"麦克风有信号但
    // 模型 0.630 阈值够不着"还是"根本没有信号"。此分支不合并上游。
    wakenet_data_ = wakenet_iface_->create(model_name, DET_MODE_90);
    if (wakenet_data_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create WakeNet model %s", model_name);
        return false;
    }

    {
        int word_num = wakenet_iface_->get_word_num(wakenet_data_);
        for (int i = 1; i <= word_num; i++) {
            float th_before = wakenet_iface_->get_det_threshold(wakenet_data_, i);
            int ok = wakenet_iface_->set_det_threshold(wakenet_data_, 0.4f, i);
            float th_after = wakenet_iface_->get_det_threshold(wakenet_data_, i);
            ESP_LOGW(TAG, "[WakeDiag] word%d threshold %.3f -> set(0.40) ret=%d -> %.3f",
                     i, th_before, ok, th_after);
        }
    }

    int frequency = wakenet_iface_->get_samp_rate(wakenet_data_);
    int audio_chunksize = wakenet_iface_->get_samp_chunksize(wakenet_data_);
    ESP_LOGI(TAG, "Wake word(%s),freq: %d, chunksize: %d", model_name, frequency, audio_chunksize);

    return true;
}

void EspWakeWord::OnWakeWordDetected(std::function<void(const std::string& wake_word)> callback) {
    wake_word_detected_callback_ = callback;
}

void EspWakeWord::Start() {
    running_ = true;
}

void EspWakeWord::Stop() {
    running_ = false;

    std::lock_guard<std::mutex> lock(input_buffer_mutex_);
    input_buffer_.clear();
}

void EspWakeWord::Feed(const std::vector<int16_t>& data) {
    if (wakenet_data_ == nullptr) {
        return;
    }

    std::lock_guard<std::mutex> lock(input_buffer_mutex_);
    // Check running state inside lock to avoid TOCTOU race with Stop()
    if (!running_) {
        return;
    }

    // ==== DIAG 分支专用：统计真正送入 WakeNet 的数据（应 ≈16000 samples/s）====
    {
        static int64_t fed_samples = 0, window_start_us = 0, sum_abs = 0;
        static int32_t fed_peak = 0;
        int64_t now_us = esp_timer_get_time();
        if (window_start_us == 0) {
            window_start_us = now_us;
        }
        for (int16_t v : data) {
            int32_t m = v < 0 ? -v : v;
            if (m > fed_peak) fed_peak = m;
            sum_abs += m;
        }
        fed_samples += (int64_t)data.size();
        if (fed_samples >= 16000) {
            int64_t elapsed_us = now_us - window_start_us;
            ESP_LOGW(TAG, "[WakeDiag] fed_rate=%u peak=%d mean_abs=%d buffered=%u",
                     (unsigned)(fed_samples * 1000000 / (elapsed_us > 0 ? elapsed_us : 1)),
                     (int)fed_peak, (int)(sum_abs / fed_samples), (unsigned)input_buffer_.size());
            fed_samples = 0;
            fed_peak = 0;
            sum_abs = 0;
            window_start_us = now_us;
        }
    }

    if (codec_->input_channels() > 1) {
        for (size_t i = 0; i < data.size(); i += codec_->input_channels()) {
            input_buffer_.push_back(data[i]);
        }
    } else {
        input_buffer_.insert(input_buffer_.end(), data.begin(), data.end());
    }

    int chunksize = wakenet_iface_->get_samp_chunksize(wakenet_data_);
    while (input_buffer_.size() >= chunksize) {
        int res = wakenet_iface_->detect(wakenet_data_, input_buffer_.data());
        if (res > 0) {
            last_detected_wake_word_ = wakenet_iface_->get_word_name(wakenet_data_, res);
            running_ = false;
            input_buffer_.clear();

            if (wake_word_detected_callback_) {
                wake_word_detected_callback_(last_detected_wake_word_);
            }
            break;
        }
        input_buffer_.erase(input_buffer_.begin(), input_buffer_.begin() + chunksize);
    }
}

size_t EspWakeWord::GetFeedSize() {
    if (wakenet_data_ == nullptr) {
        return 0;
    }
    return wakenet_iface_->get_samp_chunksize(wakenet_data_);
}

std::vector<std::string> EspWakeWord::GetWakeWords() const {
    std::vector<std::string> words;
    if (wakenet_data_ == nullptr || wakenet_iface_ == nullptr) {
        return words;
    }
    const int count = wakenet_iface_->get_word_num(wakenet_data_);
    for (int i = 1; i <= count; ++i) {
        const char* word = wakenet_iface_->get_word_name(wakenet_data_, i);
        if (word != nullptr && word[0] != '\0') {
            words.emplace_back(word);
        }
    }
    return words;
}

void EspWakeWord::EncodeWakeWordData() {
}

bool EspWakeWord::GetWakeWordOpus(std::vector<uint8_t>& opus) {
    return false;
}
