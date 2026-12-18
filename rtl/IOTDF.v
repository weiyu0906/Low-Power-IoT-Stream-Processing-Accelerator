`timescale 1ns/10ps

module IOTDF #(
    parameter P1_GATED = 1,
    parameter P2_GATED = 1,
    parameter P3_GATED = 1,
    parameter P4_GATED = 1,
    parameter A3_GATED = 1
) (
    input                  clk, rst, in_en,
    input       [7:0]      iot_in,
    input       [2:0]      fn_sel,
    output reg             busy, valid,
    output      [127:0]    iot_out
);
    `include "des_functions.vh"

    localparam [3:0] LOAD = 0, CDF_SCAN = 1, CODE_INIT = 2,
        DIVIDE = 4, SELECT = 5, LOWER = 6, UPPER = 7,
        NORMALIZE = 8, SYMBOL_OUT = 9, FINISH = 10,
        SEND_EOS = 12, WAIT_PACK = 13, FAULT = 14;
    localparam [1:0] EMIT = 0, EOS = 2, FINAL = 3;
    localparam [1:0] DOMAIN_OK = 0, UNRESOLVED_PC = 1,
        UNRESOLVED_LENGTH = 2, INVALID_PMF = 3;
    localparam B3_BOUND = 4;

    wire is_des = fn_sel == 1 || fn_sel == 2;
    wire is_encode = fn_sel == 3;
    wire is_decode = fn_sel == 4;
    // F3 先統計次數，再用同一組暫存器存 CDF。
    reg  [31:0]       arena_low;
    reg  [127:32]     arena_mid;
    reg  [1023:128]   arena_high;
    wire [1023:0] arena = {arena_high, arena_mid, arena_low};
    reg  [119:0]      stats_count;
    // 最後一格的累積次數固定為 256。
    wire [127:0] stats = {8'd0, stats_count};
    // 從 cdf_terminal 開始，累積次數都是 256。
    reg  [3:0]        cdf_terminal;
    reg  [47:0]       state_bank;
    reg  [3:0]        phase;
    reg  [1:0]        contract_status;
    reg  [7:0]        input_count, symbol_index;
    // 搜尋時指向 CDF 邊界，解出符號後保留到下一級接收。
    reg  [4:0]        boundary_index;
    reg               center_tree;
    wire [3:0] scan_index = boundary_index[3:0] - 4'd1;
    reg  [8:0]        cdf_acc;
    reg  [5:0]        reservoir_fill;
    reg  [15:0]       endpoint_low;
    reg  [15:0]       search_upper_exclusive;
    wire [15:0] search_upper = search_upper_exclusive - 16'd1;

    wire [3:0] symbol = boundary_index[3:0];
    reg  [10:0]       pending_count;
    wire [11:0] pending = {1'b0, pending_count};
    reg               des_active;
    reg  [3:0]        round_index;

    wire              response_valid;
    wire [34:0]       response;
    wire              request_ready, pack_word_valid, pack_done, pack_final_overflow;
    wire [127:0]      pack_word;
    wire response_slot = request_ready;

    // busy 控制下一個 byte。這拍 in_en 有效就要收，包含最後一個 byte。
    wire receive = in_en && (is_des ||
                   (is_encode && phase == LOAD) ||
                   (is_decode && phase != FAULT && input_count < 144));
    wire [8:0] count_after = {1'b0, input_count} + {8'd0, receive};
    wire [8:0] reserved_count = count_after + {8'd0, !busy};
    wire des_last_byte = is_des && receive && input_count == 15;
    // 第 15 個 byte 直接取 iot_in，此時 byte 4 在 arena_mid 的第二個 byte。
    wire [127:0] des_record = P1_GATED && A3_GATED
        ? {iot_in, arena_mid[127:40], arena_low} : {iot_in, arena[119:0]};
    // 輸出暫存器存 FP({R,L})，用 IP 接回下一輪的左右半部。
    wire [63:0] des_swapped_view = des_ip(pack_word[63:0]);
    wire [63:0] des_state_view = {des_swapped_view[31:0], des_swapped_view[63:32]};
    wire [47:0]       round_key;
    wire [63:0]       initial_key, original_key;
    wire              key_change;
    reg               des_pair_fine_not;
    always @(posedge clk or posedge rst) begin
        if (rst) des_pair_fine_not <= 1'b0;
        else if (is_des && (des_active || des_last_byte))
            des_pair_fine_not <= !des_last_byte && (round_index < 4'd7 || round_index == 4'd14);
    end
    b24_advanced_key key_schedule (
        .decrypt(fn_sel == 2), .round_index(round_index),
        .input_key(des_record[127:64]), .key(pack_word[127:64]),
        .round_key(round_key), .initial_key(initial_key), .updated_key(original_key),
        .key_change(key_change),
        .fine_not_forward(des_pair_fine_not)
    );
    // 在 key XOR 之後關閉閒置的 48-bit S-box 輸入。
    wire des_live = is_des && (des_active || valid);
    wire [47:0] des_box_input = {48{des_live}} &
        (des_expand(des_state_view[31:0]) ^ round_key);
    wire [31:0]       des_box_result;
    b24_des_boxes des_boxes (.mixed(des_box_input), .result(des_box_result));
    wire [31:0] next_right = des_state_view[63:32] ^ des_box_result;

    wire [15:0] low = state_bank[15:0];
    // 上界不含端點，用 0 表示 65536。
    wire [15:0] upper_exclusive = state_bank[31:16];
    wire [15:0] high = upper_exclusive - 16'd1;
    wire [15:0] code = state_bank[47:32];
    wire [15:0] range_mod = upper_exclusive - low;
    wire full_range = upper_exclusive == 0 && low == 0;
    wire [16:0] range_value = {full_range, range_mod};
    wire [16:0] code_plus_one = {1'b0, code} + 17'd1;
    wire signed [17:0] distance = $signed({1'b0, code_plus_one}) - $signed({2'b0, low});
    wire distance_in_domain = !distance[17] &&
        (upper_exclusive == 0 ? !code_plus_one[16] : code_plus_one < {1'b0, upper_exclusive});
    wire first_probe = phase == DIVIDE && boundary_index == 5'd8;
    wire div_init_legal = first_probe && distance_in_domain;
    // CDF 邊界用 256*D >= R*C 判斷，乘積保留到比較完再截位。
    wire search_active = is_decode && phase == DIVIDE;
    wire write_search_bracket = search_active && !boundary_index[0] &&
                                (!first_probe || distance_in_domain);
    wire search_last = boundary_index[0];
    wire search_commit = search_active && search_last;
    wire [24:0] search_target = {code_plus_one, 8'd0};
    wire              search_right;
    reg  [3:0]        search_next_probe;
    always @* begin
        case (boundary_index[3:1])
            3'd1: search_next_probe = search_right ? 4'd3 : 4'd1;
            3'd2: search_next_probe = search_right ? (center_tree ? 4'd5 : 4'd6) : 4'd2;
            3'd3: search_next_probe = search_right ? 4'd7 : (center_tree ? 4'd4 : 4'd5);
            3'd4: search_next_probe = search_right ? (center_tree ? 4'd10 : 4'd12)
                                                 : (center_tree ? 4'd6 : 4'd4);
            3'd5: search_next_probe = search_right ? (center_tree ? 4'd12 : 4'd11) : 4'd9;
            3'd6: search_next_probe = search_right ? 4'd14 : (center_tree ? 4'd11 : 4'd10);
            3'd7: search_next_probe = search_right ? 4'd15 : 4'd13;
            default: search_next_probe = 4'd8;
        endcase
    end
    // 最後比較的邊界 B 一定是奇數，結果只可能是 B 或 B-1。
    wire [3:0] selected = {boundary_index[3:1], search_right};
    wire [15:0]       search_lower_result, search_upper_result;

    // UPPER 這拍會移動資料，要先從舊位置取下一個 symbol。
    wire [2:0] next_row = symbol_index[7:5] + {2'd0, &symbol_index[4:0]};
    wire [3:0] next_column = symbol_index[4:1] + {3'd0, symbol_index[0]};
    // 讀完第二個 nibble 才往前移一個 byte。跨到 MID 時取還沒移位的值。
    wire [7:0] next_mid_head = symbol_index[0] && symbol_index[4:1] >= 4
        ? arena_mid[47:40] : arena_mid[39:32];
    wire [7:0] next_low_byte = P1_GATED && A3_GATED
        ? (next_column < 4 ? arena_low[8*next_column[1:0] +: 8] : next_mid_head)
        : arena[8*next_column +: 8];
    wire next_half = symbol_index[4] ^ (&symbol_index[3:0]);
    wire [63:0]       next_candidates;
    genvar block, bit_no, half_no;
    generate
        assign next_candidates[3:0] = next_row == 0
            ? (symbol_index[0] ? next_low_byte[3:0] : next_low_byte[7:4]) : 4'd0;
        assign next_candidates[7:4] = 0;
        for (block = 1; block < 8; block = block + 1) begin: replay_heads
            for (half_no = 0; half_no < 2; half_no = half_no + 1) begin: words
                localparam HEAD = 128*block+64*half_no;
                if (P1_GATED && A3_GATED) begin: split
                    wire [3:0] current_upper = arena[HEAD+4 +: 4];
                    wire [3:0] following_lower = arena[HEAD +: 4];
                    wire selects_half = next_row == block && next_half == half_no;
                    assign next_candidates[(2*block+half_no)*4 +: 4] = selects_half
                        ? (symbol_index[0] ? following_lower : current_upper) : 4'd0;
                end else if (half_no == 0) begin: indexed
                    assign next_candidates[8*block +: 4] = next_row == block
                        ? (symbol_index[0] ? arena[128*block+8*next_column +: 4]
                                           : arena[128*block+8*next_column+4 +: 4]) : 4'd0;
                end else begin: unused
                    assign next_candidates[8*block+4 +: 4] = 4'd0;
                end
            end
        end
    endgenerate
    wire [3:0]        next_replay_symbol;
    generate
        for (bit_no = 0; bit_no < 4; bit_no = bit_no + 1) begin: replay_reduce
            wire [15:0] choices;
            for (block = 0; block < 16; block = block + 1) begin: replay_word
                assign choices[block] = next_candidates[4*block+bit_no];
            end
            assign next_replay_symbol[bit_no] = |choices;
        end
    endgenerate
    wire scan_read = phase == CDF_SCAN;
    wire endpoint_upper = phase == UPPER;
    wire [3:0] update_symbol = endpoint_upper ? scan_index : boundary_index[3:0];
    wire [15:0]       bin_select;
    wire [8:0]        endpoint_cdf;
    genvar cdf_bin, cdf_bit;
    generate
        for (cdf_bin = 0; cdf_bin < 16; cdf_bin = cdf_bin + 1) begin: cdf_decode
            assign bin_select[cdf_bin] = boundary_index == cdf_bin + 1;
        end
        for (cdf_bit = 0; cdf_bit < 8; cdf_bit = cdf_bit + 1) begin: cdf_read
            wire [15:0] values;
            for (cdf_bin = 0; cdf_bin < 16; cdf_bin = cdf_bin + 1) begin: cdf_entry
                assign values[cdf_bin] = bin_select[cdf_bin] && stats[8*cdf_bin+cdf_bit];
            end
            assign endpoint_cdf[cdf_bit] = |values;
        end
    endgenerate
    assign endpoint_cdf[8] = !scan_read && boundary_index > {1'b0, cdf_terminal};
    wire endpoint_active = !is_des && (phase == LOWER || phase == UPPER || search_active);
    wire [16:0] endpoint_range = endpoint_active ? range_value : 17'd0;
    wire [8:0] active_cdf = endpoint_active ? endpoint_cdf : 9'd0;
    // CDF=256 和 range=65536 要獨立處理最高位，四組 radix-4 digit 共用 range 倍數。
    wire [17:0] range_once = {2'b0, endpoint_range[15:0]};
    wire [17:0] range_twice = range_once << 1;
    wire [17:0] range_thrice = range_once + range_twice;
    wire [23:0] product_row [0:3];
    genvar digit;
    generate for (digit = 0; digit < 4; digit = digit + 1) begin: product_digits
        wire [1:0] value = active_cdf[2*digit +: 2];
        wire [17:0] multiple = ({18{value == 2'd1}} & range_once) |
            ({18{value == 2'd2}} & range_twice) |
            ({18{value == 2'd3}} & range_thrice);
        assign product_row[digit] = {6'd0, multiple} << (2*digit);
    end endgenerate
    wire [23:0] prod_a = product_row[0], prod_b = product_row[1];
    wire [23:0] prod_c = product_row[2], prod_d = product_row[3];
    wire [23:0] carry_save_sum = prod_a ^ prod_b ^ prod_c;
    wire [23:0] carry_save_carry = ((prod_a & prod_b) | ((prod_a | prod_b) & prod_c)) << 1;
    wire [23:0] product_sum = carry_save_sum ^ carry_save_carry ^ prod_d;
    wire [23:0] product_carry = ((carry_save_sum & carry_save_carry) |
                               ((carry_save_sum | carry_save_carry) & prod_d)) << 1;
    // base 固定對齊到 byte，先用 carry-save 合併，小數進位一起留到最後的加法。
    wire [23:0] mac_base = {({16{endpoint_active}} & low), 8'd0};
    wire [23:0] mac_sum = product_sum ^ product_carry ^ mac_base;
    wire [23:0] mac_carry = ((product_sum & product_carry) |
                           ((product_sum | product_carry) & mac_base)) << 1;
    wire [23:0] fused_total = endpoint_range[16]
        ? {active_cdf[7:0], 16'd0} : mac_sum + mac_carry;
    wire [2:0]        endpoint_shift, endpoint_common;
    wire [15:0]       endpoint_base_low, endpoint_base_high;
    // F3 接正規化後的端點，F4 搜尋用移位前的絕對端點。
    wire [4:0]        norm_step_pick, norm_sign_pick;
    wire [4:0] endpoint_pick = {norm_step_pick[4:1] & {4{is_encode}},
                               norm_step_pick[0] || !is_encode};
    wire endpoint_sign = |(norm_sign_pick & {fused_total[19], fused_total[20],
                             fused_total[21], fused_total[22], fused_total[23]});
    wire [15:0] endpoint_absolute =
        ({16{endpoint_pick[0]}} & fused_total[23:8]) |
        ({16{endpoint_pick[1]}} & {endpoint_sign, fused_total[21:7]}) |
        ({16{endpoint_pick[2]}} & {endpoint_sign, fused_total[20:6]}) |
        ({16{endpoint_pick[3]}} & {endpoint_sign, fused_total[19:5]}) |
        ({16{endpoint_pick[4]}} & {endpoint_sign, fused_total[18:4]});
    // 上下界各自相乘並無條件捨去。
    wire [15:0]       group_upper_exclusive;
    wire [15:0] inclusive_endpoint = endpoint_absolute - 16'd1;
    wire [15:0] endpoint_sum = endpoint_upper ? inclusive_endpoint : endpoint_absolute;
    wire [15:0] upper_write_value = active_cdf[8] ? group_upper_exclusive : endpoint_absolute;
    wire [15:0] upper_value = upper_write_value - 16'd1;
    assign search_right = !active_cdf[8] && search_target >= {1'b0, fused_total};
    // 最左或最右的搜尋結果可能沒寫過其中一側，該側要沿用原區間端點。
    wire [15:0] probe_upper = active_cdf[8] ? upper_exclusive : endpoint_absolute;
    assign search_lower_result = search_right ? endpoint_absolute :
        (boundary_index == 5'd1 ? low : endpoint_low);
    wire [15:0] search_upper_write = search_right ?
        (boundary_index == 5'd15 ? upper_exclusive : search_upper_exclusive) : probe_upper;
    assign search_upper_result = search_upper_write - 16'd1;
    // F3 分兩拍算上下界，F4 在最後一次比較一起寫回。
    wire encode_update = 1'b0;
    wire decode_update = search_commit;
    wire e1 = !high[15];
    wire e2 = low[15];
    wire e3 = low[15:14] == 2'b01 && high[15:14] == 2'b10;
    wire needs_norm = e1 || e2 || e3;
    wire code_exhausted = input_count == 144 && reservoir_fill == 0;
    wire can_normalize = reservoir_fill != 0 || code_exhausted;
    wire [2:0]        norm_count, norm_real, norm_length, norm_last;
    wire [15:0]       group_low, group_high, norm_code;
    wire [11:0]       norm_run, group_pending;
    wire [3:0]        norm_prefix;
    wire [3:0]        reservoir_head_bits;
    wire norm_done = !needs_norm;
    wire              interval_done_after_commit;
    b3_normalizer #(.BOUND(B3_BOUND)) normalizer (
        .low(low), .high(high), .code(code), .pending(pending),
        .decode(is_decode), .available(reservoir_fill),
        .all_bytes(input_count == 144), .bits(reservoir_head_bits),
        .count(norm_count), .real_count(norm_real),
        .next_low(group_low), .next_high(), .next_code(norm_code),
        .next_pending(group_pending), .prefix(norm_prefix),
        .length(norm_length), .run(norm_run), .last(norm_last), .common_shifts(endpoint_common),
        .done_after_shift(interval_done_after_commit), .step_pick(norm_step_pick), .sign_pick(norm_sign_pick)
    );
    // 每步把區間加倍，E3 還要減 32768。多步合併後只剩最後一次 E3 的修正。
    wire final_e3 = norm_count != endpoint_common;
    wire [15:0] shifted_upper = ({16{norm_step_pick[0]}} & upper_exclusive) |
        ({16{norm_step_pick[1]}} & {upper_exclusive[14:0], 1'd0}) |
        ({16{norm_step_pick[2]}} & {upper_exclusive[13:0], 2'd0}) |
        ({16{norm_step_pick[3]}} & {upper_exclusive[12:0], 3'd0}) |
        ({16{norm_step_pick[4]}} & {upper_exclusive[11:0], 4'd0});
    assign group_upper_exclusive = shifted_upper ^ {final_e3, 15'd0};
    assign group_high = group_upper_exclusive - 16'd1;
    assign endpoint_shift = is_encode ? norm_count : 3'd0;
    assign endpoint_base_low = is_encode ? group_low : low;
    assign endpoint_base_high = is_encode ? group_high : high;

    // 從第二個符號開始，LOWER 先處理前一個符號剩下的正規化。
    wire deferred_service = is_encode && phase == LOWER && symbol_index != 0;
    wire norm_service = phase == NORMALIZE || deferred_service;
    wire [7:0] norm_symbol_index = deferred_service ? symbol_index - 8'd1 : symbol_index;
    // 1024-bit 上限包含收尾的 0，每次 shift 都會增加一個已輸出或 pending 的 bit。
    wire norm_overflow = 1'b0;
    wire norm_emit = is_encode && norm_length != 0;
    wire norm_commit = norm_service && norm_count != 0 &&
        (is_decode || (is_encode && (!norm_emit || response_slot)));
    wire [2:0] norm_applied = norm_count;
    wire [15:0] norm_low = group_low, norm_high = group_high;
    wire [11:0] norm_pending = group_pending;
    wire deferred_commit = deferred_service &&
        (norm_done || (norm_commit && interval_done_after_commit));

    wire f3_exit_after_commit = is_encode && phase == NORMALIZE &&
        norm_commit && interval_done_after_commit;
    wire f4_exit_after_commit = is_decode && norm_commit && interval_done_after_commit;
    wire f4_event = is_decode &&
        (phase == SYMBOL_OUT || (phase == NORMALIZE && (norm_done || f4_exit_after_commit)));
    wire f4_handoff = f4_event && response_slot;
    wire [34:0] norm_descriptor = {EMIT, 12'd0, norm_prefix, 2'd0, norm_length, norm_run};
    // packer 收到這筆以前，維持目前的 symbol 和 phase。
    wire emit_group = norm_service && is_encode &&
        norm_count != 0 && norm_emit;
    // FINAL 帶剩餘 pending 數，packer 依目前寫入位置決定要補多少個 1。
    wire emit_finish = phase == FINISH;
    wire finish_accept = emit_finish && response_slot && !pack_final_overflow;
    wire emit_eos = phase == SEND_EOS && (is_encode || input_count == 144);
    // 先確認 FINAL 放得下，再送出 valid。
    assign response_valid = !is_des &&
        (emit_group || finish_accept || emit_eos || f4_event);
    assign response = emit_group ? norm_descriptor :
                      emit_finish ? {FINAL, 16'd0, 5'd1, pending} :
                      emit_eos ? {EOS, 33'd0} : {EMIT, 12'd0, symbol, 5'd4, 12'd0};
    wire [4:0] pop_bits = phase == CODE_INIT && reservoir_fill >= 16 ? 5'd16 :
                         is_decode && norm_commit ? {2'b0, norm_real} : 5'd0;
    wire decode_drain = phase == SEND_EOS || phase == WAIT_PACK;
    wire append_byte = is_decode && receive && input_count >= 16 && !decode_drain;
    wire [5:0] fill_after_pop = reservoir_fill - {1'b0, pop_bits};
    wire [5:0] fill_after = fill_after_pop + (append_byte ? 6'd8 : 6'd0);
    wire [6:0] reserved_fill = {1'b0, fill_after} +
        (!busy && count_after >= 16 && count_after < 144 && !decode_drain ? 7'd8 : 7'd0);
    // 輸入每次寫一整個 byte。讀出只動讀取位置。
    reg  [4:0]        reservoir_head;
    wire              code_clk;
    always @(posedge code_clk or posedge rst) begin
        if (rst) reservoir_head <= 0;
        else if (is_decode && phase == WAIT_PACK && pack_done) reservoir_head <= 0;
        else if (is_decode && pop_bits != 0) reservoir_head <= reservoir_head + pop_bits;
    end
    wire [1:0] read_byte = reservoir_head[4:3];
    wire [7:0] head_byte = arena_low[8*read_byte +: 8];
    wire [1:0] next_byte_index = read_byte + 2'd1;
    wire [7:0] next_byte = arena_low[8*next_byte_index +: 8];
    wire [15:0] head_window = {next_byte,head_byte};
    assign reservoir_head_bits = head_window >> reservoir_head[2:0];
    wire [7:0] scan_count = endpoint_cdf[7:0];
    // 第一個符號至少出現一次，它的 8-bit 計數為 0 代表出現了 256 次。
    wire scan_count_full = scan_index == arena[3:0] && scan_count == 0;
    // CDF 掃描與 F4 收表頭共用加法器，兩者不會同時執行。
    wire cdf_accept_scan = !is_des && phase == CDF_SCAN;
    wire cdf_accept_header = is_decode && receive && input_count < 16;
    wire [8:0] cdf_increment = ({9{cdf_accept_scan}} & {scan_count_full, scan_count}) |
                               ({9{cdf_accept_header}} & {1'b0, iot_in});
    wire [9:0] cdf_sum = {1'b0, cdf_acc} + {1'b0, cdf_increment};
    // 最後一格次數為 256 減去前十五格的總和。
    wire [8:0] hist_next = scan_read && boundary_index == 5'd16
        ? 9'd256 : cdf_sum[8:0];
    // 總和超過 256 時保留錯誤值，避免截位後被當成合法 PMF。
    wire [8:0] pmf_next = cdf_sum > 10'd256 ? 9'd257 : cdf_sum[8:0];
    wire [8:0] center_start = cdf_acc == 9'd256 && cdf_terminal < 4'd6
        ? 9'd256 : {1'b0, stats[47:40]};
    wire center_majority = {1'b0, pmf_next} > ({1'b0, center_start} + 10'd128);
    wire [3:0] nibble_a = iot_in[3:0], nibble_b = iot_in[7:4];

    function [15:0] reverse16;
        input [15:0] bits;
        integer j;
        begin
            for (j = 0; j < 16; j = j + 1) reverse16[j] = bits[15-j];
        end
    endfunction

    // busy 影響下一拍，這拍已獲准的資料仍需寫入。
    wire arena_des_write = is_des && receive && !des_last_byte;
    wire arena_encode_write = is_encode && phase == LOAD && receive;
    wire arena_decode_write = is_decode && phase != FAULT && append_byte;
    wire arena_enable = arena_des_write || arena_encode_write || arena_decode_write;
    wire [6:0] arena_byte = is_des ? {3'b0, input_count[3:0]} : input_count[6:0];
    wire arena_byte_write = arena_des_write || arena_encode_write;
    wire arena_low_write = arena_decode_write || (arena_byte_write && arena_byte < 4);
    wire arena_mid_capture = arena_byte_write && arena_byte >= 4 && arena_byte < 16;
    wire arena_mid_replay = is_encode && phase == UPPER && symbol_index[0] &&
                            symbol_index[7:5] == 0 && symbol_index[4:1] >= 4;
    wire arena_mid_write = arena_mid_capture || ((P1_GATED && A3_GATED) && arena_mid_replay);
    wire [2:0] f3_mid_window_enable = {3{arena_mid_write}} & {
        arena_mid_capture || !symbol_index[4],
        arena_mid_capture ? arena_byte[3] : !(&symbol_index[4:3]),
        !arena_mid_capture || (&arena_byte[3:2])
    };
    // DES 的三個寫入區分別收 byte 4..6、7..10、11..14。
    wire des_middle = arena_byte[3] || (&arena_byte[2:0]);
    wire des_tail = arena_byte[3] && (arena_byte[2] || (&arena_byte[1:0]));
    wire [2:0] des_mid_window_enable = {3{arena_mid_capture}} &
        {des_tail, des_middle && !des_tail, !des_middle};
    wire [2:0] mid_window_enable = is_des ? des_mid_window_enable : f3_mid_window_enable;
    wire arena_high_write = arena_encode_write && arena_byte >= 16;
    // 同一 byte 的兩個 nibble 都用完，才移動選到的區塊。
    wire replay_shift = is_encode && (phase == UPPER || encode_update) && !symbol_index[0] &&
                        symbol_index[7:5] != 0;
    wire split_replay_shift = replay_shift && !(&symbol_index[3:1]);
    wire [2:0] high_row = arena_high_write ? arena_byte[6:4] : symbol_index[7:5];
    wire [7:0] high_input = arena_high_write ? iot_in : 8'd0;
    wire              arena_low_clk, arena_mid_clk, arena_high_clk;
    wire              arena_clk;
    generate
        if (P1_GATED && A3_GATED) begin: arena_regions
            TLATNCAX20 low_gate (.CK(clk), .E(arena_low_write), .ECK(arena_low_clk));
            wire [7:0] mid_data = arena_mid_capture ? iot_in : 8'd0;
            genvar mid_window;
            for (mid_window=0; mid_window<3; mid_window=mid_window+1) begin: mid_lane
                wire window_clk;
                TLATNCAX6 gate (.CK(clk), .E(mid_window_enable[mid_window]), .ECK(window_clk));
                if (mid_window == 2) begin: tail
                    always @(posedge window_clk) arena_mid[127:96] <= {mid_data, arena_mid[127:104]};
                end else begin: head
                    always @(posedge window_clk)
                        arena_mid[32+32*mid_window +: 32] <= {
                            is_des ? mid_data : arena_mid[64+32*mid_window +: 8],
                            arena_mid[40+32*mid_window +: 24]};
                end
            end
            // 每列 16 bytes，每四個 bytes 共用一個寫入時鐘。
            wire replay_service_clk;
            TLATNCAX20 replay_gate (.CK(clk), .E(arena_high_write || split_replay_shift),
                                   .ECK(replay_service_clk));
            genvar bank;
            for (bank = 4; bank < 32; bank = bank + 1) begin: high_bank
                localparam HALF = (bank % 4) / 2;
                localparam TAIL = bank % 2;
                wire window_active =
                    (arena_high_write && arena_byte[3] == HALF && (TAIL || arena_byte[2])) ||
                    (split_replay_shift && symbol_index[4] == HALF && (!TAIL || !symbol_index[3]));
                wire capture_block = !rst && window_active && high_row == bank / 4;
                wire block_clk;
                TLATNCAX6 gate (.CK(replay_service_clk), .E(capture_block), .ECK(block_clk));
                if (bank % 2 == 1) begin: tail
                    always @(posedge block_clk)
                        arena_high[bank*32 +: 32] <= {high_input, arena_high[bank*32+8 +: 24]};
                end else begin: body
                    always @(posedge block_clk)
                        arena_high[bank*32 +: 32] <= arena_high[bank*32+8 +: 32];
                end
            end
            assign arena_clk = 1'b0;
        end else begin: arena_shared
            if (P1_GATED) begin: gated
                TLATNCAX20 gate_cell (.CK(clk), .E(arena_enable), .ECK(arena_clk));
            end else begin: ungated
                assign arena_clk = clk;
            end
            assign arena_low_clk = arena_clk;
            assign arena_mid_clk = arena_clk;
            assign arena_high_clk = arena_clk;
        end
    endgenerate

    genvar arena_lane;
    generate
        for (arena_lane = 0; arena_lane < 128; arena_lane = arena_lane + 1) begin: arena_lanes
            wire write_byte = arena_byte_write && arena_byte == arena_lane;
            if (arena_lane < 4) begin: low_lane
                // F4 空槽的第一筆會覆寫全部 32 bits，其他模式先收資料再讀。
                always @(posedge arena_low_clk) begin
                    if (write_byte) arena_low[arena_lane*8 +: 8] <= iot_in;
                    else if (arena_decode_write)
                        if (input_count == 16)
                            arena_low[arena_lane*8 +: 8] <= arena_lane == 0 ? iot_in : 8'd0;
                        else if (input_count[1:0] == arena_lane)
                            arena_low[arena_lane*8 +: 8] <= iot_in;
                end
            end else if (arena_lane < 16) begin: mid_lane
                if (!(P1_GATED && A3_GATED)) begin: indexed_capture
                    always @(posedge arena_mid_clk) begin
                        if (!rst && write_byte) arena_mid[arena_lane*8 +: 8] <= iot_in;
                    end
                end
            end else if (!P1_GATED || !A3_GATED) begin: high_lane
                always @(posedge arena_high_clk) begin
                    if (!rst && write_byte) arena_high[arena_lane*8 +: 8] <= iot_in;
                end
            end
        end
    endgenerate

    wire des_output_write = is_des && des_active && round_index == 15;
    // 16 輪剛好轉完 28 個位置，最後可以用反向 PC1 還原 key。
    wire [63:0] initial_des_state = des_ip(des_record[63:0]);
    wire des_work_write = is_des && (des_last_byte || des_active);
    wire [127:0] des_beat = des_last_byte
        ? {initial_key, des_fp({initial_des_state[31:0], initial_des_state[63:32]})}
        : {original_key, des_fp({next_right, des_state_view[31:0]})};
    b0_packer #(.P4_GATED(P4_GATED), .RUN_COUNT_BITS(10)) packer (
        .clk(clk), .rst(rst), .request_valid(response_valid), .request(response),
        .request_ready(request_ready), .word_valid(pack_word_valid),
        .word_data(pack_word), .frame_done(pack_done),
        .final_overflow(pack_final_overflow),
        .des_write(des_work_write), .des_data(des_beat),
        .direct_symbol(f4_event),
        .des_key_write(is_des && (des_last_byte || (des_active && key_change)))
    );
    assign iot_out = pack_word;

    wire stats_header_write = !rst && is_decode && phase != FAULT &&
                              receive && input_count < 16;
    wire stats_hist_write = !rst && is_encode && phase == LOAD && receive;
    wire stats_scan_write = !rst && is_encode && phase == CDF_SCAN;
    wire stats_initialize = stats_hist_write && input_count == 0;
    wire [7:0] stats_prefix = stats_header_write ? pmf_next[7:0] : hist_next[7:0];
    localparam STATS_GROUP = 2;
    wire [15:0]       stats_bin_write;
    wire [15:0]       stats_clock_enables;
    wire [15:0]       stats_clocks;

    genvar group, bin, hist_bit;
    generate
        for (group = 0; group < 16 / STATS_GROUP; group = group + 1) begin: stats_groups
            wire enable = |stats_bin_write[group*STATS_GROUP +: STATS_GROUP];
            assign stats_clock_enables[group] = enable;
            if (P3_GATED) begin: gated
                TLATNCAX6 gate (.CK(clk), .E(enable), .ECK(stats_clocks[group]));
            end else begin: plain
                assign stats_clocks[group] = clk;
            end
        end
        for (group = 16 / STATS_GROUP; group < 16; group = group + 1) begin: unused_stats_groups
            assign stats_clocks[group] = 1'b0;
            assign stats_clock_enables[group] = 1'b0;
        end

        assign stats_bin_write[15] = 1'b0;
        for (bin = 0; bin < 15; bin = bin + 1) begin: stats_bin
            wire [7:0] count = stats[bin*8 +: 8];
            wire hit_a = nibble_a == bin;
            wire hit_b = nibble_b == bin;
            wire header_write = stats_header_write && input_count[3:0] == bin;
            wire hist_write = stats_hist_write && (hit_a || hit_b);
            wire scan_write = stats_scan_write && bin_select[bin];
            wire prefix_write = header_write || scan_write;
            assign stats_bin_write[bin] = prefix_write || hist_write || stats_initialize;

            // 同一個 bin 每拍最多加 2，加 1 時才需要看最低位的進位。
            wire both_hits = hit_a && hit_b;
            wire count_step = hist_write && !stats_initialize;
            wire second_toggle = count_step && (both_hits || count[0]);
            wire [7:0] incremented;
            assign incremented[0] = count[0] ^ (count_step && !both_hits);
            assign incremented[1] = count[1] ^ second_toggle;
            for (hist_bit = 2; hist_bit < 8; hist_bit = hist_bit + 1) begin: carry_bit
                assign incremented[hist_bit] = count[hist_bit] ^
                    (second_toggle && (&count[hist_bit-1:1]));
            end

            // F3 第一個 byte 初始化全部 bin，F4 每個表頭 byte 初始化自己的 bin。
            wire [7:0] first_count = {6'd0, both_hits, hit_a ^ hit_b};
            wire [7:0] next_count =
                ({8{prefix_write}} & stats_prefix) |
                ({8{stats_initialize}} & first_count) |
                ({8{!stats_initialize && !prefix_write}} & incremented);
            always @(posedge stats_clocks[bin / STATS_GROUP]) begin
                stats_count[bin*8 +: 8] <= next_count;
            end
        end
    endgenerate

    // 各組暫存器在對應資料要更新時才開 clock。
    wire endpoint_write = !is_des && ((write_search_bracket && search_right) ||
        (phase == LOWER && (!deferred_service || deferred_commit)));
    wire cdf_write = !is_des && (phase == CDF_SCAN ||
        (is_decode && phase != FAULT && receive && input_count < 16) ||
        (phase == WAIT_PACK && pack_done));
    wire length_write = is_encode &&
        (norm_commit || finish_accept);
    wire              endpoint_clk, cdf_clk, length_clk;
    generate
        if (A3_GATED) begin: service_clocks
            TLATNCAX6 endpoint_gate (.CK(clk), .E(endpoint_write), .ECK(endpoint_clk));
            TLATNCAX6 cdf_gate (.CK(clk), .E(cdf_write), .ECK(cdf_clk));
            TLATNCAX20 length_gate (.CK(clk), .E(length_write), .ECK(length_clk));
        end else begin: ungated_services
            assign endpoint_clk = clk;
            assign cdf_clk = clk;
            assign length_clk = clk;
        end
    endgenerate

    // F3 在 LOWER 寫回，F4 只在搜尋下界改變時寫回。
    always @(posedge endpoint_clk) begin
        if (endpoint_write) endpoint_low <= endpoint_absolute;
    end

    always @(posedge cdf_clk or posedge rst) begin
        if (rst) begin
            cdf_acc <= 0;
            cdf_terminal <= 0;
        end else if (!is_des) begin
            if (phase == WAIT_PACK && pack_done) begin
                cdf_acc <= 0;
                cdf_terminal <= 0;
            end else if (phase == CDF_SCAN) begin
                cdf_acc <= hist_next;
                if (!cdf_acc[8] && hist_next[8]) cdf_terminal <= scan_index;
            end else if (is_decode && phase != FAULT && receive && input_count < 16) begin
                cdf_acc <= pmf_next;
                if (!cdf_acc[8] && pmf_next == 256) cdf_terminal <= input_count[3:0];
            end
        end
    end

    always @(posedge length_clk or posedge rst) begin
        if (rst) pending_count <= 0;
        else if (is_encode && finish_accept) pending_count <= 0;
        else if (is_encode && norm_commit) pending_count <= norm_pending[10:0];
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            busy <= 1'b1;
            valid <= 0;
            phase <= LOAD;
            contract_status <= DOMAIN_OK;
            input_count <= 0;
            symbol_index <= 0;
            reservoir_fill <= 0;
            boundary_index <= 0;
            center_tree <= 0;
            des_active <= 0;
            round_index <= 0;
        end else begin
            valid <= 0;
            if (receive) input_count <= count_after[7:0];
            if (stats_header_write && input_count == 8'd9) center_tree <= center_majority;

            if (is_des) begin
                busy <= reserved_count >= 16;
                if (des_active) begin
                    round_index <= round_index + 1'b1;
                    if (round_index == 15) begin
                        valid <= 1;
                        des_active <= 0;
                    end
                end
                if (des_last_byte) begin
                    des_active <= 1;
                    round_index <= 0;
                    input_count <= 0;
                    busy <= 0;
                end
            end else begin
                if (pack_word_valid) begin
                    valid <= 1;
                end
                if (is_decode && phase != FAULT) begin
                    busy <= reserved_count >= 144 || (!decode_drain && reserved_fill > 24);
                    reservoir_fill <= decode_drain ? 6'd0 : fill_after;
                end

                case (phase)
                    LOAD: if (is_encode) begin
                        busy <= reserved_count >= 128;
                        if (receive) begin
                            if (input_count == 127) begin
                                phase <= CDF_SCAN;
                                boundary_index <= 5'd1;
                            end
                        end
                    end else if (is_decode && receive && input_count == 15) begin
                        if (pmf_next == 256) phase <= CODE_INIT;
                        else begin
                            phase <= FAULT;
                            contract_status <= INVALID_PMF;
                        end
                    end
                    CDF_SCAN: begin
                        if (boundary_index == 5'd16) begin
                            phase <= LOWER;
                            boundary_index <= {1'b0, arena[3:0]};
                        end else boundary_index <= boundary_index + 1'b1;
                    end
                    CODE_INIT: if (reservoir_fill >= 16) begin
                        phase <= DIVIDE;
                        boundary_index <= 5'd8;
                    end
                    DIVIDE: begin
                        if (first_probe && !distance_in_domain) begin
                            phase <= FAULT;
                            contract_status <= UNRESOLVED_PC;
                        end else if (search_last) begin
                            boundary_index <= {1'b0, selected};
                            phase <= NORMALIZE;
                        end else boundary_index <= {1'b0, search_next_probe};
                    end
                    LOWER: begin
                            if (decode_update) phase <= NORMALIZE;
                            else if (encode_update) begin
                                if (symbol_index == 255) phase <= NORMALIZE;
                                else symbol_index <= symbol_index + 1'b1;
                            end else if (!deferred_service || deferred_commit) begin
                                phase <= UPPER;
                                boundary_index <= boundary_index + 1'b1;
                            end
                    end
                    UPPER: begin
                        if (is_encode && symbol_index != 255) begin
                            symbol_index <= symbol_index + 1'b1;
                            boundary_index <= {1'b0, next_replay_symbol};
                            phase <= LOWER;
                        end else phase <= NORMALIZE;
                    end
                    NORMALIZE: begin
                        if (norm_done) begin
                            if (is_decode) phase <= SYMBOL_OUT;
                            else if (symbol_index == 255) phase <= FINISH;
                            else begin
                                symbol_index <= symbol_index + 1'b1;
                                phase <= LOWER;
                            end
                        end else if (norm_commit) begin
                            if (!is_decode) begin
                                if (f3_exit_after_commit) begin
                                    if (symbol_index == 255) phase <= FINISH;
                                    else begin
                                        symbol_index <= symbol_index + 1'b1;
                                        phase <= LOWER;
                                    end
                                end
                            end
                        end
                    end
                    SYMBOL_OUT: ;

                    FINISH: if (pack_final_overflow) begin
                        contract_status <= UNRESOLVED_LENGTH;
                        phase <= FAULT;
                    end else if (response_slot) begin
                        phase <= SEND_EOS;
                    end
                    SEND_EOS: if (response_slot && (is_encode || input_count == 144)) begin
                        phase <= WAIT_PACK;
                    end
                    WAIT_PACK: if (pack_done) begin
                        input_count <= 0;
                        symbol_index <= 0;
                        reservoir_fill <= 0;
                        busy <= 0;
                        phase <= LOAD;
                    end
                    FAULT: busy <= 1;
                    default: phase <= FAULT;
                endcase

                // 最後一個有效 bit 被讀出的同一拍就能完成正規化，packer 忙時留在 SYMBOL_OUT。
                if (f4_exit_after_commit && !response_slot)
                    phase <= SYMBOL_OUT;
                if (f4_handoff) begin
                    if (symbol_index == 255) phase <= SEND_EOS;
                    else begin
                        symbol_index <= symbol_index + 1'b1;
                        phase <= DIVIDE;
                        boundary_index <= 5'd8;
                    end
                end
            end
        end
    end
    // F3 只更新區間。F4 初始化或消耗正規化位元時才更新 code。
    wire code_init_write = phase == CODE_INIT && reservoir_fill >= 16;
    wire frame_state_clear = phase == WAIT_PACK && pack_done;
    wire des_state_write = 1'b0;
    wire ac_norm_write = norm_commit && !deferred_commit;
    wire state_write = des_state_write ||
        (!is_des && (phase == UPPER || encode_update || decode_update || ac_norm_write || frame_state_clear));
    wire code_write = des_state_write ||
        (is_decode && (code_init_write || ac_norm_write || frame_state_clear));
    wire              state_clk;
    generate
        if (A3_GATED) begin: interval_clock
            TLATNCAX20 gate_cell (.CK(clk), .E(state_write), .ECK(state_clk));
            TLATNCAX20 code_gate (.CK(clk), .E(code_write), .ECK(code_clk));
        end else begin: interval_clock_control
            assign state_clk = clk;
            assign code_clk = clk;
        end
    endgenerate

    always @(posedge state_clk or posedge rst) begin
        if (rst) state_bank[31:0] <= 32'd0;
        else if (frame_state_clear) state_bank[31:0] <= 32'd0;
        else if (search_commit) state_bank[31:0] <= {search_upper_write, search_lower_result};
        else if (phase == UPPER) state_bank[31:0] <= {upper_write_value, endpoint_low};
        else if (ac_norm_write) state_bank[31:0] <= {group_upper_exclusive, norm_low};
    end

    always @(posedge code_clk or posedge rst) begin
        if (rst) state_bank[47:32] <= 16'd0;
        else if (is_decode) begin
            if (frame_state_clear) state_bank[47:32] <= 16'd0;
            else if (code_init_write) state_bank[47:32] <= reverse16(arena[15:0]);
            else if (ac_norm_write) state_bank[47:32] <= norm_code;
        end
    end

    // probe 順序決定 clock enable，比較結果決定是否寫入上界。
    wire q8_write = write_search_bracket;
    wire              q8_clk;
    generate
        if (A3_GATED) begin: q8_clock
            TLATNCAX20 gate_cell (.CK(clk), .E(q8_write), .ECK(q8_clk));
        end else begin: q8_clock_control
            assign q8_clk = clk;
        end
    endgenerate
    always @(posedge q8_clk) begin
        if (q8_write && !search_right) search_upper_exclusive <= probe_upper;
    end
endmodule

// E3 保留符號位並移除 bit 14；E1/E2 移除符號位。其餘位元直接依移位次數選取。
module b3_normalizer #(
    parameter BOUND = 4
) (
    input       [15:0]     low, high, code,
    input       [11:0]     pending,
    input                  decode,
    input       [5:0]      available,
    input                  all_bytes,
    input       [3:0]      bits,
    output reg  [2:0]      count,
    output      [2:0]      real_count,
    output reg  [15:0]     next_low, next_high, next_code,
    output      [11:0]     next_pending,
    output      [3:0]      prefix,
    output      [2:0]      length,
    output      [11:0]     run,
    output      [2:0]      last,
    output      [2:0]      common_shifts,
    output reg             done_after_shift,
    output      [4:0]      step_pick, sign_pick
);
    // 先處理相同前綴，進入 E3 之後維持兩端不同的符號位。
    wire [3:0]        take, common, code_bit;
    wire [4:0]        equal_prefix, interval_ready;
    genvar offset;
    generate for (offset = 0; offset <= 4; offset = offset + 1) begin: exit_test
        assign equal_prefix[offset] = low[15:15-offset] == high[15:15-offset];
        // 移動 offset 位後，比較原區間最高 offset+1 位就能判斷前綴是否相同。
        assign interval_ready[offset] = !equal_prefix[offset] &&
                                        !(low[14-offset] && !high[14-offset]);
    end endgenerate
    genvar i;
    generate for (i = 0; i < 4; i = i + 1) begin: step
        wire has_bit = available > i;
        wire eligible = (i < BOUND) && (!decode || has_bit || all_bytes);
        wire e3_pair = low[14-i] && !high[14-i];
        assign common[i] = equal_prefix[i] && eligible;
        if (i == 0) assign take[i] = eligible && (equal_prefix[i] || e3_pair);
        else assign take[i] = take[i-1] && eligible && (equal_prefix[i] || e3_pair);
        assign code_bit[i] = has_bit ? bits[i] : 1'b1;
    end endgenerate

    wire [2:0] common_count = {common[3], common[1] && !common[3],
                               (common[0] && !common[1]) || (common[2] && !common[3])};
    wire [4:0] sign_at = {common[3], common[2] && !common[3], common[1] && !common[2],
                          common[0] && !common[1], !common[0]};
    assign sign_pick = sign_at;
    assign step_pick = {take[3], take[2] && !take[3], take[1] && !take[2],
                        take[0] && !take[1], !take[0]};
    wire low_sign = |(sign_at & {low[11], low[12], low[13], low[14], low[15]});
    wire high_sign = |(sign_at & {high[11], high[12], high[13], high[14], high[15]});
    wire code_sign = |(sign_at & {code[11], code[12], code[13], code[14], code[15]});

    always @* begin
        count = 0;
        done_after_shift = interval_ready[0];
        next_low = low;
        next_high = high;
        next_code = code;
        if (take[3]) begin
            count = 4;
            done_after_shift = interval_ready[4];
            next_low = {low_sign, low[10:0], 4'b0};
            next_high = {high_sign, high[10:0], 4'b1111};
            next_code = {code_sign, code[10:0], code_bit[0], code_bit[1], code_bit[2], code_bit[3]};
        end else if (take[2]) begin
            count = 3;
            done_after_shift = interval_ready[3];
            next_low = {low_sign, low[11:0], 3'b0};
            next_high = {high_sign, high[11:0], 3'b111};
            next_code = {code_sign, code[11:0], code_bit[0], code_bit[1], code_bit[2]};
        end else if (take[1]) begin
            count = 2;
            done_after_shift = interval_ready[2];
            next_low = {low_sign, low[12:0], 2'b0};
            next_high = {high_sign, high[12:0], 2'b11};
            next_code = {code_sign, code[12:0], code_bit[0], code_bit[1]};
        end else if (take[0]) begin
            count = 1;
            done_after_shift = interval_ready[1];
            next_low = {low_sign, low[13:0], 1'b0};
            next_high = {high_sign, high[13:0], 1'b1};
            next_code = {code_sign, code[13:0], code_bit[0]};
        end
    end

    assign common_shifts = common_count;
    assign real_count = !decode ? 3'd0 : available < {3'd0, count} ? available[2:0] : count;
    assign prefix = {low[12], low[13], low[14], low[15]};
    assign length = common_count;
    assign run = pending;
    assign last = common_count == 0 ? 3'd0 : common_count - 3'd1;
    assign next_pending = decode ? pending :
        common[0] ? {9'd0, (count - common_count)} : pending + {9'd0, count};
endmodule


module b24_des_boxes (
    input       [47:0]     mixed,
    output      [31:0]     result
);
    `include "des_functions.vh"
    assign result = des_permute_p({
        des_s1(mixed[47 -: 6]), des_s2(mixed[41 -: 6]),
        des_s3(mixed[35 -: 6]), des_s4(mixed[29 -: 6]),
        des_s5(mixed[23 -: 6]), des_s6(mixed[17 -: 6]),
        des_s7(mixed[11 -: 6]), des_s8(mixed[5 -: 6])
    });
endmodule

module b24_advanced_key (
    input                  decrypt,
    input       [3:0]      round_index,
    input       [63:0]     input_key, key,
    output      [47:0]     round_key,
    output      [63:0]     initial_key, updated_key,
    output                 key_change,
    input                  fine_not_forward
);
    `include "des_functions.vh"
    function [63:0] pack_key;
        input [63:0] key_permuted;
        begin
            pack_key = {
                key_permuted[56], key_permuted[48], key_permuted[40], key_permuted[8], key_permuted[12], key_permuted[20], key_permuted[28], key_permuted[7],
                key_permuted[57], key_permuted[49], key_permuted[41], key_permuted[9], key_permuted[13], key_permuted[21], key_permuted[29], key_permuted[6],
                key_permuted[58], key_permuted[50], key_permuted[42], key_permuted[10], key_permuted[14], key_permuted[22], key_permuted[30], key_permuted[5],
                key_permuted[59], key_permuted[51], key_permuted[43], key_permuted[11], key_permuted[15], key_permuted[23], key_permuted[31], key_permuted[4],
                key_permuted[60], key_permuted[52], key_permuted[44], key_permuted[36], key_permuted[16], key_permuted[24], key_permuted[32], key_permuted[3],
                key_permuted[61], key_permuted[53], key_permuted[45], key_permuted[37], key_permuted[17], key_permuted[25], key_permuted[33], key_permuted[2],
                key_permuted[62], key_permuted[54], key_permuted[46], key_permuted[38], key_permuted[18], key_permuted[26], key_permuted[34], key_permuted[1],
                key_permuted[63], key_permuted[55], key_permuted[47], key_permuted[39], key_permuted[19], key_permuted[27], key_permuted[35], key_permuted[0]
            };
        end
    endfunction
    wire [55:0] cd = des_pc1(key);
    wire [27:0] c = cd[55:28], d = cd[27:0];
    localparam [15:0] MOVE = 16'h7f7f;
    wire fine = ~(fine_not_forward ^ decrypt);
    wire [55:0] rotate_one = {c[26:0], c[27], d[26:0], d[27]};
    wire [55:0] rotate_two = decrypt
        ? {c[1:0], c[27:2], d[1:0], d[27:2]}
        : {c[25:0], c[27:26], d[25:0], d[27:26]};
    // C/D 暫存器每次轉兩位，需要多轉一位時在 PC2 的輸入處選取。
    assign key_change = MOVE[round_index];
    assign round_key = fine ? des_pc2(rotate_one) : des_pc2(cd);
    assign initial_key = input_key;
    assign updated_key = key_change ? pack_key({rotate_two, key[56], key[48], key[40], key[32], key[24], key[16], key[8], key[0]}) : key;
endmodule
