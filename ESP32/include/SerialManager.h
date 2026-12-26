#pragma once
#include <Arduino.h>
#include <MessageTools.h>
#include "CommManager.fwd.h"
#include "SerialManager.fwd.h"
#include <DiyFrameStream.h>
#include "ICommChannel.h"

class SerialManager {
    public:
        bool setup(Stream *serial, CommManager *comm_manager, ICommChannel::OnGatewayPayload on_gateway_payload);
        void update_force_and_position(float &f_contact_point, float &x_contact_point);
        bool send_message_to_host(const Message &message, const uint8_t *raw_data, uint32_t len_raw_data);
        // Frames to the host lost to a full/stalled USB writer, cumulative.
        uint32_t usb_lost_frames(void) const {
            return frame_stream.cut_frames() + frame_stream.dropped_frames();
        }

    protected:
        void process(void);
        static void task_func(void *pv_parameters) {
            SerialManager *manager = (SerialManager *)pv_parameters;
            delay(1000);
            for (;;) {
                manager->process();
                delay(1);
            }
        }
        uint32_t ti_last_state_frame = 0;
        /* Axis related */
        float _f_contact_point = 0.0f;
        float _x_contact_point = 0.0f;
        // Largest frame (protobuf + CRC) in either direction; Message_size is 987.
        static constexpr size_t kSerialRxBufferSize = 1024;
        DiyFraming::FrameStreamWithBuffers<kSerialRxBufferSize> frame_stream;
        ICommChannel::OnGatewayPayload _on_host_payload;
        uint32_t _overflows_logged = 0;
        static void on_frame(void *ctx, const uint8_t *data, size_t len);
        Message state_message = Message_init_default;
        CommManager *comm_manager;
};
