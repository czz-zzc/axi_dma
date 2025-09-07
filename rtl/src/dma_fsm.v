// Project: DMA Controller
// Author: czz
// Date: 2025-06-07
// Description: This module implements a finite state machine (FSM) for a DMA controller.
// 1.manages the state transitions between idle, check, run, and done states.
// 2.handles DMA descriptor configurations, including source and destination addresses, number of bytes, and read/write modes.
// 3.manages the DMA slice indices for read and write operations.one by one run the DMA descriptors, and when all descriptors are done, it sets the done signal.
// 4.checks for configuration errors and handles DMA operations based on the provided descriptors.
 
module dma_fsm #(
parameter DMA_ADDR_WIDTH  = 32, // Address width for DMA
parameter DMA_DATA_WIDTH  = 64  // Data width for DMA (32 or 64 bits)
)(
input                                               clk,
input                                               rst_n,
// From/To CSRs
input   [DMA_ADDR_WIDTH-1:0]                        csr_dma_single_trans_bytes,
input   [DMA_ADDR_WIDTH-1:0]                        csr_dma_total_trans_bytes,
input   [DMA_ADDR_WIDTH-1:0]                        csr_src_addr,           //the address must aligned to 4 bytes/8bytes.
input   [DMA_ADDR_WIDTH-1:0]                        csr_dst_addr,           //the address must aligned to 4 bytes/8bytes.
input   [15:0]                                      csr_src_jump_num,
input   [15:0]                                      csr_dst_jump_num,
input   [DMA_ADDR_WIDTH-1:0]                        csr_src_jump_gap,       //the gap must aligned to 4 bytes/8bytes.
input   [DMA_ADDR_WIDTH-1:0]                        csr_dst_jump_gap,       //the gap must aligned to 4 bytes/8bytes.
output  [15:0]                                      csr_src_jump_state,
output  [15:0]                                      csr_dst_jump_state,

input                                               csr_dma_start,
output                                              csr_dma_done,    
output  [1:0]                                       csr_dma_status, // 00: idle, 01: check, 10: run, 11: done   
input                                               csr_dma_err_clr,
output                                              csr_dma_err, 
output  [1:0]                                       csr_dma_err_type,
output  [DMA_ADDR_WIDTH-1:0]                        csr_dma_err_addr,

// To/From axi2fifo
input                                               dma_axi_err_valid,
input   [DMA_ADDR_WIDTH-1:0]                        dma_axi_err_addr,
input                                               dma_axi_err_type, // 1'b0 for read, 1'b1 for write
// To/From DMA slice rx
output  reg [DMA_ADDR_WIDTH-1:0]                    dma_rd_length,
output  reg [DMA_ADDR_WIDTH-1:0]                    dma_rd_start_addr,
output  reg                                         dma_rd_slice_valid,
input                                               dma_rd_slice_done,

// To/From DMA slice tx
output  reg [DMA_ADDR_WIDTH-1:0]                    dma_tx_length,
output  reg [DMA_ADDR_WIDTH-1:0]                    dma_tx_start_addr,
output  reg                                         dma_tx_slice_valid,
input                                               dma_tx_slice_done,

// To/From axi2fifo
input                                               dma_axi_pending
);


localparam LSB_MASK   = (DMA_DATA_WIDTH == 32) ? 2 : 3; // LSB mask for 32-bit or 64-bit data width

localparam DMA_IDLE    = 2'b00;
localparam DMA_CHECK   = 2'b01;
localparam DMA_RUN     = 2'b10;
localparam DMA_DONE    = 2'b11;


reg [1:0] curt_state;
reg [1:0] next_state;

reg       dma_config_error;
wire      dma_rd_tx_pending;

always@ (posedge clk or negedge rst_n) begin
    if (~rst_n) begin
        curt_state  <= 'b0;
    end else begin
        curt_state  <= next_state;
    end
end

always@(*) begin
    case (curt_state)
        DMA_IDLE:       next_state = csr_dma_start ? DMA_CHECK : DMA_IDLE;
        DMA_CHECK:      next_state = dma_config_error ? DMA_DONE : DMA_RUN;
        DMA_RUN:        next_state = (dma_axi_pending | dma_rd_tx_pending) ? DMA_RUN : DMA_DONE;
        DMA_DONE:       next_state = csr_dma_start ? DMA_DONE : DMA_IDLE;
        default:        next_state = DMA_IDLE;
    endcase
end

// DMA dma_rd_start addr process
reg [15:0] dma_rd_jump_remain_cnt;

assign csr_src_jump_state = dma_rd_jump_remain_cnt;

always@(posedge clk or negedge rst_n) begin
    if (~rst_n) begin
        dma_rd_slice_valid      <= 1'b0;
        dma_rd_start_addr       <=  'b0;
        dma_rd_jump_remain_cnt  <=  'b0;
        dma_rd_length           <=  'b0;
    end else begin
        if (curt_state == DMA_CHECK && (dma_config_error == 1'b0)) begin//lock enable in this state
            dma_rd_slice_valid      <= 1'b1;
            dma_rd_start_addr       <= csr_src_addr;
            dma_rd_jump_remain_cnt  <= csr_src_jump_num;
            if(csr_src_jump_num==1'b1)begin
                dma_rd_length       <= csr_dma_total_trans_bytes;
            end else begin
                dma_rd_length       <= csr_dma_single_trans_bytes;
            end
        end else if (dma_rd_slice_done) begin
            dma_rd_start_addr       <= dma_rd_start_addr + csr_src_jump_gap;
            dma_rd_jump_remain_cnt  <= dma_rd_jump_remain_cnt - 1'b1;
            if(dma_rd_jump_remain_cnt == 16'b1)begin
                dma_rd_slice_valid  <= 1'b0;
            end
        end
    end
end

// DMA dma_tx_start addr process
reg [15:0] dma_tx_jump_remain_cnt;

assign csr_dst_jump_state = dma_tx_jump_remain_cnt;

always@(posedge clk or negedge rst_n) begin
    if (~rst_n) begin
        dma_tx_slice_valid      <= 1'b0;
        dma_tx_start_addr       <=  'b0;
        dma_tx_jump_remain_cnt  <=  'b0;
        dma_tx_length           <=  'b0;
    end else begin
        if (curt_state == DMA_CHECK && (dma_config_error == 1'b0)) begin//lock enable in this state
            dma_tx_slice_valid      <= 1'b1;
            dma_tx_start_addr       <= csr_dst_addr;
            dma_tx_jump_remain_cnt  <= csr_dst_jump_num;
            if(csr_dst_jump_num==1'b1)begin
                dma_tx_length       <= csr_dma_total_trans_bytes;
            end else begin
                dma_tx_length       <= csr_dma_single_trans_bytes;
            end
        end else if (dma_tx_slice_done) begin
            dma_tx_start_addr       <= dma_tx_start_addr + csr_dst_jump_gap;
            dma_tx_jump_remain_cnt  <= dma_tx_jump_remain_cnt - 1'b1;
            if(dma_tx_jump_remain_cnt == 16'b1)begin
                dma_tx_slice_valid      <= 1'b0;
            end
        end
    end
end

assign dma_rd_tx_pending = dma_tx_slice_valid | dma_rd_slice_valid;

assign csr_dma_done = (curt_state == DMA_DONE);
assign csr_dma_status = curt_state;

//check dma config error
// check if dma length is valid
// check jump num cfg right
// address is aligned to 4 bytes/8 bytes.
reg err_flg;
wire jump_cfg_no_err;

assign jump_cfg_no_err = (csr_src_jump_num == 16'b1 && csr_dst_jump_num != 16'b0) || (csr_src_jump_num != 16'b0 && csr_dst_jump_num == 16'b1);

always@(*) begin
    if( ((csr_dma_single_trans_bytes == 0) || (csr_dma_single_trans_bytes[LSB_MASK-1:0] != 0)) 
     || ((csr_dma_total_trans_bytes == 0) || (csr_dma_total_trans_bytes[LSB_MASK-1:0] != 0)) 
     || (jump_cfg_no_err == 0) 
     || (csr_src_addr[LSB_MASK-1:0] != 0) 
     || (csr_dst_addr[LSB_MASK-1:0] != 0) 
     || (csr_src_jump_gap[LSB_MASK-1:0] != 0)
     || (csr_dst_jump_gap[LSB_MASK-1:0] != 0))begin
        err_flg = 1'b1;   
    end else begin
        err_flg = 1'b0;
    end
end


always@(posedge clk or negedge rst_n) begin
    if (~rst_n) begin
        dma_config_error <= 1'b0;
    end else begin
        if(csr_dma_err_clr)begin
            dma_config_error <= 1'b0;
        end else if ((curt_state == DMA_IDLE) && csr_dma_start) begin
            dma_config_error <= err_flg;
        end
    end
end

assign csr_dma_err = dma_config_error | dma_axi_err_valid;
//assign csr_dma_err_type = {dma_config_error,dma_axi_err_type};
assign csr_dma_err_type = dma_config_error  ? 2'b11 : 
                          dma_axi_err_valid ? (dma_axi_err_type ? 2'b10 :2'b01) : 2'b00;
assign csr_dma_err_addr = dma_config_error ? 'b0 : dma_axi_err_addr;


endmodule


