#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "doctest/doctest.h"

#include <cstdint>
#include <vector>

#include "AudioDecoderWav.h"
#include "AudioSourceMemory.h"

namespace
{
void put_u16le(std::vector<uint8_t> &data, size_t offset, uint16_t value)
{
    data[offset] = static_cast<uint8_t>(value);
    data[offset + 1] = static_cast<uint8_t>(value >> 8);
}

void put_u32le(std::vector<uint8_t> &data, size_t offset, uint32_t value)
{
    data[offset] = static_cast<uint8_t>(value);
    data[offset + 1] = static_cast<uint8_t>(value >> 8);
    data[offset + 2] = static_cast<uint8_t>(value >> 16);
    data[offset + 3] = static_cast<uint8_t>(value >> 24);
}

std::vector<uint8_t> make_pcm_wav(uint16_t channels,
                                  uint16_t bits_per_sample,
                                  uint32_t sample_rate,
                                  const std::vector<uint8_t> &pcm)
{
    std::vector<uint8_t> wav(44 + pcm.size(), 0);
    wav[0] = 'R';
    wav[1] = 'I';
    wav[2] = 'F';
    wav[3] = 'F';
    put_u32le(wav, 4, static_cast<uint32_t>(wav.size() - 8));
    wav[8] = 'W';
    wav[9] = 'A';
    wav[10] = 'V';
    wav[11] = 'E';
    wav[12] = 'f';
    wav[13] = 'm';
    wav[14] = 't';
    wav[15] = ' ';
    put_u32le(wav, 16, 16);
    put_u16le(wav, 20, 1);
    put_u16le(wav, 22, channels);
    put_u32le(wav, 24, sample_rate);
    const uint16_t block_align = static_cast<uint16_t>(channels * (bits_per_sample / 8));
    put_u32le(wav, 28, sample_rate * block_align);
    put_u16le(wav, 32, block_align);
    put_u16le(wav, 34, bits_per_sample);
    wav[36] = 'd';
    wav[37] = 'a';
    wav[38] = 't';
    wav[39] = 'a';
    put_u32le(wav, 40, static_cast<uint32_t>(pcm.size()));
    for (size_t i = 0; i < pcm.size(); ++i)
        wav[44 + i] = pcm[i];
    return wav;
}

bool open_decoder(const std::vector<uint8_t> &wav,
                  AudioSourceMemory *source,
                  AudioDecoderWav *decoder,
                  AudioError *error)
{
    source->set_data(wav.data(), wav.size(), "audio/wav");
    if (!source->open("memory://"))
        return false;
    return decoder->open(*source, error);
}

TEST_CASE("wav decodes and seeks on frame boundaries")
{
    const std::vector<uint8_t> wav = make_pcm_wav(1, 8, 1000, {0, 128, 255, 64});
    AudioSourceMemory source;
    AudioDecoderWav decoder;
    AudioError error = AudioError::NONE;
    REQUIRE(open_decoder(wav, &source, &decoder, &error));
    CHECK(decoder.duration_ms() == 4);

    int16_t frames[4] = {};
    size_t produced = 0;
    uint32_t consumed = 0;
    REQUIRE(decoder.decode(source, frames, 2, &produced, &consumed, &error));
    CHECK(produced == 2);
    CHECK(frames[0] == -32768);
    CHECK(frames[1] == 0);

    REQUIRE(decoder.seek_ms(source, 2, &error));
    CHECK(decoder.position_ms() == 2);
    REQUIRE(decoder.decode(source, frames, 2, &produced, &consumed, &error));
    CHECK(produced == 2);
    CHECK(frames[0] == 32512);
    CHECK(frames[1] == -16384);

    REQUIRE(decoder.seek_ms(source, 1000, &error));
    CHECK(decoder.position_ms() == 4);
    CHECK(decoder.frames_remaining() == 0);
}

TEST_CASE("wav downmixes stereo 16 bit")
{
    const std::vector<uint8_t> wav = make_pcm_wav(2, 16, 8000,
                                                  {0xE8, 0x03, 0x18, 0xFC,
                                                   0xFF, 0x7F, 0xFF, 0x7F});
    AudioSourceMemory source;
    AudioDecoderWav decoder;
    AudioError error = AudioError::NONE;
    REQUIRE(open_decoder(wav, &source, &decoder, &error));

    int16_t frames[2] = {};
    size_t produced = 0;
    uint32_t consumed = 0;
    REQUIRE(decoder.decode(source, frames, 2, &produced, &consumed, &error));
    CHECK(produced == 2);
    CHECK(frames[0] == 0);
    CHECK(frames[1] == 32767);
}

TEST_CASE("wav rejects truncated riff")
{
    std::vector<uint8_t> wav = make_pcm_wav(1, 8, 8000, {128, 128});
    put_u32le(wav, 4, static_cast<uint32_t>(wav.size() + 100));
    AudioSourceMemory source;
    AudioDecoderWav decoder;
    AudioError error = AudioError::NONE;
    CHECK_FALSE(open_decoder(wav, &source, &decoder, &error));
    CHECK(static_cast<uint8_t>(error) == static_cast<uint8_t>(AudioError::UNSUPPORTED_FORMAT));
}

TEST_CASE("wav rejects invalid chunk size")
{
    std::vector<uint8_t> wav = make_pcm_wav(1, 8, 8000, {128, 128});
    wav[12] = 'J';
    wav[13] = 'U';
    wav[14] = 'N';
    wav[15] = 'K';
    put_u32le(wav, 16, 0xFFFFFFFFU);
    AudioSourceMemory source;
    AudioDecoderWav decoder;
    AudioError error = AudioError::NONE;
    CHECK_FALSE(open_decoder(wav, &source, &decoder, &error));
    CHECK(static_cast<uint8_t>(error) == static_cast<uint8_t>(AudioError::UNSUPPORTED_FORMAT));
}

TEST_CASE("wav rejects inconsistent format fields")
{
    std::vector<uint8_t> wav = make_pcm_wav(1, 16, 8000, {0, 0});
    put_u16le(wav, 32, 1);
    AudioSourceMemory source;
    AudioDecoderWav decoder;
    AudioError error = AudioError::NONE;
    CHECK_FALSE(open_decoder(wav, &source, &decoder, &error));
    CHECK(static_cast<uint8_t>(error) == static_cast<uint8_t>(AudioError::UNSUPPORTED_FORMAT));
}
}
