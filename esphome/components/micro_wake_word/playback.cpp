#include "micro_wake_word.h"

#ifdef USE_MICRO_WAKE_WORD_PLAYBACK
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::micro_wake_word {

void MicroWakeWord::set_playback_rejection(i2s_audio::I2SAudioSpeaker *speaker, WakeWordModel *target,
                                           WakeWordModel *reference, uint32_t window_ms) {
  this->playback_speaker_ = speaker;
  this->playback_target_ = target;
  this->playback_model_ = reference;
  this->playback_model_->enable();
  this->playback_window_ms_ = window_ms;
}

void MicroWakeWord::receive_playback_(const uint8_t *pcm, size_t frames, const audio::AudioStreamInfo &format) {
  const uint32_t now = millis();
  const uint32_t rate = format.get_sample_rate();
  const uint8_t width = format.samples_to_bytes(1);
  const uint8_t channels = format.get_channels();
  if (rate == 0 || rate > 384000 || width == 0 || width > 4 || channels == 0)
    return;

  // Clock the end of a word through the model, then stop feeding idle DMA silence.
  if (now - this->last_pcm_ms_ > 1000 || rate != this->playback_rate_) {
    if (pcm == nullptr)
      return;
    this->playback_rate_ = rate;
    this->playback_phase_ = 0;
    this->playback_sum_ = 0;
    this->playback_count_ = 0;
    this->playback_fill_ = 0;
    ++this->playback_block_.sequence;
  }
  if (pcm != nullptr)
    this->last_pcm_ms_ = now;

  for (size_t i = 0; i < frames; ++i) {
    int32_t mono = 0;
    if (pcm != nullptr) {
      for (uint8_t c = 0; c < channels; ++c) {
        if (width == 1) {
          mono += static_cast<int8_t>(*pcm) * 256;
        } else {
          int16_t sample;
          memcpy(&sample, pcm + width - sizeof(sample), sizeof(sample));
          mono += sample;
        }
        pcm += width;
      }
      mono /= channels;
    }
    // Average the input frames covered by each 16 kHz output sample. Keep fractional
    // phase across DMA writes for rates such as 44.1 kHz.
    this->playback_sum_ += mono;
    ++this->playback_count_;
    this->playback_phase_ += 16000;
    if (this->playback_phase_ < rate)
      continue;
    const int16_t sample = this->playback_sum_ / this->playback_count_;
    this->playback_sum_ = 0;
    this->playback_count_ = 0;
    do {
      this->playback_phase_ -= rate;
      this->playback_block_.samples[this->playback_fill_++] = sample;
      if (this->playback_fill_ == 160) {
        this->playback_block_.time_ms = now;
        // Never stall DMA for inference. A sequence gap invalidates stale model state.
        xQueueSend(this->playback_queue_, &this->playback_block_, 0);
        ++this->playback_block_.sequence;
        this->playback_fill_ = 0;
      }
    } while (this->playback_phase_ >= rate);
  }
}

void MicroWakeWord::process_playback_() {
  if (this->playback_queue_ == nullptr)
    return;
  if (this->playback_matched_ && millis() - this->matched_ms_ > this->playback_window_ms_)
    this->playback_matched_ = false;
  PlaybackBlock block;
  for (unsigned i = 0; i < 8 && xQueueReceive(this->playback_queue_, &block, 0); ++i) {
    if (block.sequence != this->next_sequence_) {
      FrontendReset(&this->playback_frontend_);
      this->playback_model_->restart_playback_stream();
      this->playback_failed_ = false;
      this->playback_above_ = false;
      this->playback_matched_ = false;
    }
    this->next_sequence_ = block.sequence + 1;
    if (this->playback_failed_)
      continue;
    size_t offset = 0;
    while (offset < 160) {
      int8_t features[PREPROCESSOR_FEATURE_SIZE];
      size_t used;
      const bool ready =
          generate_features_(this->playback_frontend_, block.samples + offset, 160 - offset, features, &used);
      offset += used;
      if (!ready)
        continue;
      if (!this->playback_model_->perform_streaming_inference(features)) {
        ESP_LOGE("micro_wake_word", "Playback inference failed");
        this->playback_matched_ = false;
        this->playback_failed_ = true;
        break;
      }
      if (!this->playback_model_->get_unprocessed_probability_status())
        continue;
      const bool above = this->playback_model_->playback_detected() && this->playback_audible_.load();
      if (above) {
        // The microphone can recognize a later part of the same word. Keep the
        // window open while the outgoing word is still above threshold.
        this->matched_ms_ = block.time_ms;
        this->playback_matched_ = true;
        if (!this->playback_above_) {
          ESP_LOGD("micro_wake_word", "Matched '%s' in playback", this->playback_model_->get_wake_word().c_str());
        }
      }
      this->playback_above_ = above;
    }
  }
}

}  // namespace esphome::micro_wake_word
#endif
