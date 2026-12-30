// Hardware over-current / over-voltage shutdown latch. Either fault flag
// arms the FSM; the next clock latches shutdown high and it stays latched
// until an external clear pulse returns the FSM to idle.
module fault_latch (
    input wire clk,
    input wire rst_n,
    input wire i_fault,
    input wire v_fault,
    input wire clear,
    output reg shutdown
);

    reg [1:0] state;

    always @(posedge clk) begin
        if (!rst_n) begin
            state <= 0;
            shutdown <= 0;
        end else begin
            if (state == 0) begin
                if (i_fault || v_fault) begin
                    state <= 1;
                end
            end else if (state == 1) begin
                state <= 2;
                shutdown <= 1;
            end else begin
                if (clear) begin
                    state <= 0;
                    shutdown <= 0;
                end
            end
        end
    end

endmodule