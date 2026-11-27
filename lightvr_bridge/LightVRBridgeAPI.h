#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void LightVRBridge_StartBridge();
void LightVRBridge_StopBridge();
int LightVRBridge_GetSnapshotJson(char* outBuf, int maxLen);
int LightVRBridge_ProcessClientResponse(const char* reqJson);
void LightVRBridge_SetBinaryFrame(const uint8_t* frame_data, size_t frame_size);
void LightVRBridge_SetBinaryFrameWithCodec(const uint8_t* frame_data, size_t frame_size, uint8_t codec_type);
void LightVRBridge_SetSelectedCodec(uint8_t codec_type); // 0 = JPEG, 1 = H.264
typedef void (*CodecChangeCallbackFunc)(uint8_t codec_type);
void LightVRBridge_SetCodecChangeCallback(CodecChangeCallbackFunc callback);

#ifdef __cplusplus
}
#endif
