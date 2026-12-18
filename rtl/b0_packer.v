`timescale 1ns/10ps

// 輸入欄位依序為 opcode[1:0]、prefix[15:0]、length[4:0]、run_count[11:0]。
module b0_packer #(parameter P4_GATED = 1, RUN_COUNT_BITS = 12) (
    input                  clk, rst,
    input                  request_valid,
    input       [34:0]     request,
    output                 request_ready,
    output                 word_valid,
    output      [127:0]    word_data,
    output                 frame_done,
    input                  des_write,
    input       [127:0]    des_data,
    input                  direct_symbol, des_key_write,
    output                 final_overflow
);
    localparam [1:0] EMIT = 0, RUN = 1, EOS = 2, FINAL = 3;
    reg  [22+RUN_COUNT_BITS:0] front_storage;
    wire [34:0] front = {front_storage[22+RUN_COUNT_BITS:RUN_COUNT_BITS],
        {(12-RUN_COUNT_BITS){1'b0}}, front_storage[RUN_COUNT_BITS-1:0]};
    reg               occupancy;
    reg               prefix_started, follow_bit;
    reg  [127:0]      partial;
    reg  [7:0]        fill;
    reg  [2:0]        beat_index;
    wire [34:0] head = front;
    wire [1:0] opcode = head[34:33];
    wire [15:0] prefix = head[32:17];
    wire [4:0] length = head[16:12];
    wire [11:0] remaining = head[11:0];
    wire first_bit = opcode == EMIT && remaining != 0 && !prefix_started;
    wire run_phase = opcode == RUN || (opcode == EMIT && remaining != 0 && prefix_started);
    wire [11:0] demand = run_phase ? remaining : first_bit ? 12'd1 : {7'd0, length};
    wire [4:0] width_limit = fill[7] ? 5'd0 :
        (&fill[6:4] ? (5'd16 - {1'b0, fill[3:0]}) : 5'd16);
    wire [4:0] combined_size = {1'b0, remaining[3:0]} + length;
    wire combined = first_bit && remaining < 12'd13 &&
                    combined_size <= width_limit && length != 0;
    wire [4:0] take = combined ? combined_size : demand >= {7'd0, width_limit} ? width_limit : demand[4:0];
    wire service = occupancy != 0 && opcode != EOS && take != 0;
    wire [4:0] new_length = run_phase ? length : length - take;
    wire [11:0] new_remaining = run_phase ? remaining - {7'd0, take} : remaining;
    wire [15:0] new_prefix = run_phase ? prefix : prefix >> take;
    wire [15:0] mask = 16'hffff >> (5'd16 - take);
    wire run_bit = opcode == RUN ? prefix[0] : follow_bit;
    wire [15:0] run_mask = 16'hfffe & (16'hffff >> (5'd15 - {1'b0, remaining[3:0]}));
    wire [15:0] combined_chunk = ((prefix & 16'hfffe) << remaining[3:0]) |
                                 ({16{!prefix[0]}} & run_mask) | {15'd0, prefix[0]};
    wire [15:0] chunk = combined ? combined_chunk & mask :
                        (run_phase ? {16{run_bit}} : prefix) & mask;
    wire pop = frame_done || (service && (combined || (new_length == 0 && new_remaining == 0)));
    // 短前綴可以直接寫入 F4 共用的通道，接近字尾時要先確認剩餘空間。
    wire [2:0] direct_length = request[14:12];
    wire [3:0] word_tail = {2'd0, fill[1:0]} + {1'b0, direct_length};
    wire              final_request;
    wire [9:0]        final_ones;
    wire short_prefix = ((request[34:33] == EMIT && request[11:0] == 0) ||
                         (final_request && final_ones == 0)) &&
                        request[16:15] == 0 && direct_length != 0 && direct_length <= 4 &&
                        (!(&fill[6:2]) || word_tail <= 4);
    wire direct_write = (direct_symbol || short_prefix) &&
                        request_valid && !occupancy && !fill[7];
    wire push = request_valid && request_ready && !direct_write;
    wire append = service || direct_write;

    // 第八個輸出字等到 EOS 確認後才送出。
    assign frame_done = fill == 128 && beat_index == 7 && occupancy != 0 && opcode == EOS;
    assign word_valid = fill == 128 && (beat_index != 7 || frame_done);
    assign word_data = partial;
    assign final_request = request[34:33] == FINAL;
    assign request_ready = !occupancy || pop;
    // pop 同拍仍要計入舊資料最後一次寫入。已滿的 word 算 128 bits。
    wire check_final = final_request && request_ready;
    wire [7:0] terminal_fill = ({8{check_final}} & fill) +
        {3'd0, (take & {5{check_final && service}})};
    wire [2:0] terminal_beat = ({3{check_final}} & beat_index) + {2'd0, terminal_fill[7]};
    assign final_ones = ~{terminal_beat, terminal_fill[6:0]};
    wire [11:0] final_pending = {12{check_final}} & request[11:0];
    assign final_overflow = check_final &&
        ((beat_index == 7 && terminal_fill[7]) || final_pending > {2'd0, final_ones});

    // 最後先送 0，pending 與剩餘填充位全部送 1。
    wire [11:0] input_run = final_request ? {2'd0, final_ones} : request[11:0];
    wire [1:0] input_opcode = {2{!final_request}} & request[34:33];

    wire service_write = push || append || word_valid;
    wire              service_clk, packer_parent_clk;
    generate
        if (P4_GATED) begin: packer_parent
            TLATNCAX6 gate (.CK(clk), .E(des_write || service_write), .ECK(packer_parent_clk));
        end else begin: packer_parent_plain
            assign packer_parent_clk = clk;
        end
    endgenerate
    generate
        if (P4_GATED) begin: service_clock
            TLATNCAX20 gate (.CK(packer_parent_clk), .E(service_write), .ECK(service_clk));
        end else begin: ungated_service
            assign service_clk = clk;
        end
    endgenerate

    // 先累積到 16 bits 再寫入對應位置，不足 16 bits 的部分留到下次。
    reg  [15:0]       residue;
    wire [3:0] direct_mask = 4'b1111 >> (3'd4 - direct_length);
    wire [15:0] append_chunk = direct_write ? {12'd0, request[20:17] & direct_mask} : chunk;
    wire [4:0] append_take = direct_write ? {2'd0, direct_length} : take;
    wire [31:0] assembled = {16'd0, residue} | ({16'd0, append_chunk} << fill[3:0]);
    wire [4:0] residue_length = {1'b0, fill[3:0]} + append_take;
    wire quantum_write = append && residue_length >= 16;
    wire [7:0]        partial_enables, partial_clocks;
    genvar word_lane;
    generate for (word_lane = 0; word_lane < 8; word_lane = word_lane + 1) begin: beat_lane
        wire write_lane = quantum_write && fill[6:4] == word_lane;
        wire write_des_lane = word_lane < 4 ? des_write : des_key_write;
        assign partial_enables[word_lane] = write_des_lane || write_lane;
        if (P4_GATED) begin: gated
            TLATNCAX6 gate (.CK(packer_parent_clk), .E(partial_enables[word_lane]), .ECK(partial_clocks[word_lane]));
        end else begin: plain
            assign partial_clocks[word_lane] = clk;
        end
        always @(posedge partial_clocks[word_lane]) begin
            if (write_des_lane) partial[16*word_lane +: 16] <= des_data[16*word_lane +: 16];
            else if (P4_GATED || write_lane) partial[16*word_lane +: 16] <= assembled[15:0];
        end
    end endgenerate
    always @(posedge service_clk or posedge rst) begin
        if (rst) residue <= 0;
        else if (append) residue <= quantum_write ? assembled[31:16] : assembled[15:0];
    end

    always @(posedge service_clk or posedge rst) begin
        if (rst) begin
            occupancy <= 0;
            front_storage <= 0;
            prefix_started <= 0;
            follow_bit <= 0;
            fill <= 0;
            beat_index <= 0;
        end else begin
            if (word_valid) begin
                fill <= 0;
                beat_index <= beat_index + 1'b1;
            end else if (append) begin
                fill <= fill + {3'd0, append_take};
            end

            if (push) front_storage <= {input_opcode, request[32:12], input_run[RUN_COUNT_BITS-1:0]};
            else if (service && !pop) front_storage <= {opcode, new_prefix, new_length, new_remaining[RUN_COUNT_BITS-1:0]};
            if (pop) prefix_started <= 0;
            else if (service && first_bit) begin
                prefix_started <= 1;
                follow_bit <= !prefix[0];
            end
            if (push || pop) occupancy <= push;
        end
    end
endmodule
