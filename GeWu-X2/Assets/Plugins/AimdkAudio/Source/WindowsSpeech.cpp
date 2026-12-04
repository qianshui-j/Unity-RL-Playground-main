#include <windows.h>
#include <sapi.h>

// Synthesize to a WAV file only. Unity owns speaker output and playback state.
extern "C" __declspec(dllexport) HRESULT __cdecl X02SynthesizeSpeech(
    const wchar_t* text, const wchar_t* wavePath)
{
    if (!text || !*text || !wavePath || !*wavePath)
        return E_INVALIDARG;
    HRESULT initialized = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
    if (FAILED(initialized))
        return initialized;
    ISpVoice* voice = nullptr;
    ISpStream* stream = nullptr;
    ISpObjectTokenCategory* category = nullptr;
    IEnumSpObjectTokens* tokens = nullptr;
    ISpObjectToken* token = nullptr;
    WAVEFORMATEX format = {};
    format.wFormatTag = WAVE_FORMAT_PCM;
    format.nChannels = 1;
    format.nSamplesPerSec = 16000;
    format.wBitsPerSample = 16;
    format.nBlockAlign = 2;
    format.nAvgBytesPerSec = 32000;
    HRESULT result = CoCreateInstance(CLSID_SpVoice, nullptr, CLSCTX_INPROC_SERVER,
        IID_ISpVoice, reinterpret_cast<void**>(&voice));
    if (SUCCEEDED(result))
        result = CoCreateInstance(CLSID_SpStream, nullptr, CLSCTX_INPROC_SERVER,
            IID_ISpStream, reinterpret_cast<void**>(&stream));
    if (SUCCEEDED(result))
        result = stream->BindToFile(wavePath, SPFM_CREATE_ALWAYS, &SPDFID_WaveFormatEx, &format, 0);
    if (SUCCEEDED(result))
        result = voice->SetOutput(stream, FALSE);
    if (SUCCEEDED(result))
    {
        bool chinese = false;
        for (const wchar_t* cursor = text; *cursor; ++cursor)
            chinese |= *cursor >= 0x3400 && *cursor <= 0x9fff;
        // Retain the installed default voice when the preferred language is absent.
        if (chinese && SUCCEEDED(CoCreateInstance(CLSID_SpObjectTokenCategory, nullptr,
            CLSCTX_INPROC_SERVER, IID_ISpObjectTokenCategory, reinterpret_cast<void**>(&category))) &&
            SUCCEEDED(category->SetId(SPCAT_VOICES, FALSE)) &&
            SUCCEEDED(category->EnumTokens(L"Language=804", nullptr, &tokens)) &&
            tokens->Next(1, &token, nullptr) == S_OK)
            voice->SetVoice(token);
        result = voice->Speak(text, SPF_DEFAULT | SPF_IS_NOT_XML, nullptr);
        HRESULT closed = stream->Close();
        if (SUCCEEDED(result))
            result = closed;
    }
    if (token) token->Release();
    if (tokens) tokens->Release();
    if (category) category->Release();
    if (voice) voice->Release();
    if (stream) stream->Release();
    CoUninitialize();
    return result;
}
