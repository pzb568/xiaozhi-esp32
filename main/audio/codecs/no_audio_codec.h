#ifndef _NO_AUDIO_CODEC_H
#define _NO_AUDIO_CODEC_H

#include "audio_codec.h"

#include <driver/gpio.h>
#include <driver/i2s_pdm.h>
#include <atomic>
#include <mutex>

class NoAudioCodec : public AudioCodec {
protected:
    std::mutex data_if_mutex_;
    // 立体声帧结构标志：由板级构造参数（NoAudioCodecDuplex 的 stereo_slots）决定，
    // 核心代码不按板型 #ifdef 判断。为 true 时使用标准 I2S 立体声帧（每帧 64 SCK），
    // INMP441/MAX98357 数据在其中一个 slot，软件按交错格式折叠/展开；
    // 默认 false 即上游的 mono 行为。
    bool stereo_slots_ = false;
    // RX slot 选择：固定 0 = 偶数索引 slot（实测 INMP441 数据所在 slot）。
    int stereo_slot_index_ = 0;
    // 启用输入后需丢弃的帧数（INMP441 启动瞬态）
    int rx_warmup_frames_ = 0;
    // 首次启用输入标志：冷启动需要较长的 warmup 丢弃上电瞬态，
    // 之后每轮对话重新启用输入只需很短的预热，否则会削掉说话开头。
    bool input_cold_start_ = true;
    // ISR counter: TX DMA buffers that physically left the codec. Written from
    // the on_sent ISR only, read from task code.
    std::atomic<uint32_t> tx_buffers_sent_{0};
    // Buffers that must leave before drained: written by Write() (output task)
    // and EnableOutput(false) (power timer), read by IsOutputDrained().
    std::atomic<uint32_t> tx_target_buffers_{0};
    uint32_t tx_dma_desc_num_ = 0;    // 0 = tracking not initialized (drained)

    void InitTxDmaTracking(const i2s_chan_config_t& cfg);
    // IRAM_ATTR on the definition: part of the on_sent ISR call path.
    void OnTxBufferSent();
    void RecordTxWrite();
    bool IsOutputDrained() const override;
    virtual int Write(const int16_t* data, int samples) override;
    virtual int Read(int16_t* dest, int samples) override;
    virtual void EnableInput(bool enable) override;
    virtual void EnableOutput(bool enable) override;

private:
    // IRAM_ATTR on the definition: runs in ISR context when a TX DMA buffer has
    // physically left the codec. Keeps the whole ISR call path in IRAM.
    static bool TxSentCallback(i2s_chan_handle_t, i2s_event_data_t*, void* user);

public:
    virtual ~NoAudioCodec();
};

class NoAudioCodecDuplex : public NoAudioCodec {
public:
    // stereo_slots: 由板级决定是否使用 64-SCK 标准 I2S 立体声帧（INMP441 一类麦克风需要）。
    // 默认 false 保持上游 mono 行为，因此核心代码无需按板型 #ifdef。
    NoAudioCodecDuplex(int input_sample_rate, int output_sample_rate, gpio_num_t bclk,
                       gpio_num_t ws, gpio_num_t dout, gpio_num_t din, bool stereo_slots = false);
};

class NoAudioCodecSimplex : public NoAudioCodec {
public:
    NoAudioCodecSimplex(int input_sample_rate, int output_sample_rate, gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout, gpio_num_t mic_sck, gpio_num_t mic_ws, gpio_num_t mic_din);
    NoAudioCodecSimplex(int input_sample_rate, int output_sample_rate, gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout, i2s_std_slot_mask_t spk_slot_mask, gpio_num_t mic_sck, gpio_num_t mic_ws, gpio_num_t mic_din, i2s_std_slot_mask_t mic_slot_mask);
};

class NoAudioCodecSimplexPdm : public NoAudioCodec {
public:
    NoAudioCodecSimplexPdm(int input_sample_rate, int output_sample_rate, gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout, gpio_num_t mic_sck,  gpio_num_t mic_din);
    NoAudioCodecSimplexPdm(int input_sample_rate, int output_sample_rate, gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout, i2s_std_slot_mask_t spk_slot_mask, gpio_num_t mic_sck,  gpio_num_t mic_din);
    int Read(int16_t* dest, int samples);
};

#endif // _NO_AUDIO_CODEC_H
