#ifdef BUILD_ATARI

#include "audio.h"

#include "fujiCommandID.h"

sioAudio audioDev;

void sioAudio::transaction_begin(transState_t expectMoreData)
{
    SYSTEM_BUS.transaction_accept(expectMoreData);
}

void sioAudio::transaction_complete()
{
    SYSTEM_BUS.transaction_success();
}

void sioAudio::transaction_error()
{
    SYSTEM_BUS.transaction_error();
}

success_is_true sioAudio::transaction_get(void *data, size_t len)
{
    if (SYSTEM_BUS.transaction_get(data, len).is_error())
        RETURN_ERROR_AS_FALSE();

    RETURN_SUCCESS_AS_TRUE();
}

void sioAudio::transaction_put(const void *data, size_t len, bool err)
{
    SYSTEM_BUS.transaction_send(data, len, err);
}

void sioAudio::sio_process(const FujiSIOPacket &packet)
{
    switch (packet.command())
    {
    case CMD::AUDIO_STATUS:
        sio_status(packet);
        break;
    case CMD::AUDIO_CAPABILITIES:
        audiocmd_capabilities(packet.param8(0));
        break;
    case CMD::AUDIO_SET_SOURCE:
        audiocmd_set_source(packet.param16(0));
        break;
    case CMD::AUDIO_PLAY:
        audiocmd_play(packet.param8(0));
        break;
    case CMD::AUDIO_PAUSE:
        audiocmd_pause();
        break;
    case CMD::AUDIO_RESUME:
        audiocmd_resume();
        break;
    case CMD::AUDIO_STOP:
        audiocmd_stop();
        break;
    case CMD::AUDIO_SET_VOLUME:
        audiocmd_set_volume(packet.param8(0), true);
        break;
    case CMD::AUDIO_GET_INFO:
        audiocmd_get_info();
        break;
    case CMD::AUDIO_GET_METADATA:
        audiocmd_get_metadata(packet.param8(0), packet.param8(1));
        break;
    case CMD::AUDIO_SEEK:
        audiocmd_seek(0);
        break;
    default:
        transaction_error();
        break;
    }
}

#endif // BUILD_ATARI
