`timescale 1ns/10ps

// RTL-only functional view of slow.lib TLATNCAX20, latch_posedge.
// Gate simulation links the unchanged course tsmc13_neg.v with SDF.
module TLATNCAX20 (output ECK, input E, CK);
    reg               enabled;
    always @* if (!CK) enabled = E;
    assign ECK = CK && enabled;
endmodule
