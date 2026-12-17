module rec_exfat_writer #(parameter integer PREALLOC_CLUSTERS=16, SAMPLE_RATE_HZ=11025, parameter bit USE_CMD25=1) (
    input wire clk, launch, cancel_probe, input wire [1:0] mode, input wire [271:0] filename,
    output reg done=0, output reg opened=0, output reg [7:0] error=0,
    input wire sample_valid, stream_finished, overflow, pcm_writing, size_limit,
    input wire [9:0] fill, input wire [31:0] packed_payload,
    output wire allow_samples, begin_file, sector_saved,
    output reg sd_req=0, output reg [2:0] sd_op=0, output reg [31:0] lba=0,
    input wire sd_done, input wire [7:0] sd_error, input wire [31:0] last_lba,
    output reg sd_owns_ram=0, output reg bank=0, output wire [8:0] addr,
    output reg we=0, output reg [7:0] wd=0, input wire [7:0] rd
);
// exFAT 1.0, one FAT, 512-byte sectors, 128 KiB clusters.
// Metadata and samples share the two banks of the existing sector RAM.
// Mount checks, directory-field decoding and sector addressing execute in
// the internal microsequencer. Block allocation, closing and the packer
// handshake use the outer state machine. This file contains the entire ROM.
// A validated volume fits in 32-bit sectors with 256 sectors per cluster;
// 25 bits suffice for cluster numbers including the scan's end sentinel.
typedef enum logic [6:0] {
    IDLE, MICRO, FINISH, INIT_OK, BOOT,
    MOUNT_OK, CHECK_BOOT, CHECK_BYTE, CHECK_NEXT,
    CHECK_SUM, CHECK_WAIT, CHECK_WORD, PREP_NAME, HASH_NAME, ROOT_BEGIN, DIR_READ,
    DIR_ENTRY, DIR_DECODE, DIR_COMPARE, DIR_NEXT, DIR_LINK, DIR_LINKED,
    DIR_END, MARK_DIRTY, FLAGS_READ, FLAGS_WRITE, FLAGS_FLUSH, ALLOC_BEGIN, MAP_READ,
    MAP_ADDR, MAP_BYTE, MAP_BIT, MAP_NEXT, MAP_LINKED, MAP_WRITE, NO_SPACE,
    RUN_TAKE, RUN_NEXT, RUN_FAT_READ, RUN_FAT_INIT, RUN_TAIL_LINK, RUN_READY,
    SWITCH_CLUSTER, SWITCH_DONE, TRIM_START, TRIM_FAT, TRIM_MAP, TRIM_WAIT, TRIM_BYTE, TRIM_NEXT, TRIM_FLUSH,
    ALLOC_EOC, ALLOC_LINK, ALLOC_READY, FAT_READ, FAT_WORD, FAT_UPDATE,
    FAT_WRITE, CHAR_WORD, ROOT_ZERO, ROOT_ZERO_WRITE, ROOT_ZERO_NEXT,
    ROOT_EXTEND, ROOT_EXTENDED, HEADER, PAD_SECTOR, HEADER_FLUSH,
    HEADER_WRITTEN, AUDIO, AUDIO_NEXT, AUDIO_FLUSH, AUDIO_SAVED,
    CLOSE_HEADER, CLOSE_PATCH, CLOSE_DIR, SET_BEGIN, SET_BYTE,
    SET_READ, SET_WRITE, SET_FLUSH, FAT_FLUSH, SET_END, CLEAN, CLEAN_DONE,
    NAME_READ, NAME_FOLD, PREP_USE, HASH_USE, CHAR_READ, CHAR_TEST,
    SET_ENCODE, SET_SUM, SET_STORE
} state_t;
state_t state=IDLE, resume_state, fat_return, flag_return;
reg [1:0] action;
reg [24:0] clusters, root, cluster_max;
reg volume_dirty;
reg [31:0] boot_sum;
reg [3:0] boot_sector;
reg [7:0] entry_type, disk_len;
reg [15:0] disk_hash;
reg [24:0] system_cluster;
reg [1:0] byte_no;
reg [8:0] offset;
reg [5:0] name_len, name_pos;
reg [15:0] name_hash, set_sum;
reg [2:0] needed, free_count;
reg [24:0] dir, dir_budget, bitmap_first;
reg found_upcase;
reg [7:0] sector_no;
reg [3:0] slot;
reg [31:0] entry_lba[0:4];
reg [3:0] entry_slot[0:4];
reg candidate, expect_stream;
reg [3:0] char_no;
reg [24:0] fat_target;
reg [31:0] fat_value, fat_next;
reg fat_edit;
reg [24:0] bitmap_cluster, candidate_cluster;
reg [7:0] bitmap_sector, map_byte;
reg [8:0] map_offset;
reg [2:0] bit_no;
reg [24:0] first_cluster, tail_cluster;
reg [31:0] data_lba;
// A run never crosses a sector of either metadata structure.
localparam integer RUN_LIMIT = PREALLOC_CLUSTERS < 1 ? 1 :
                               PREALLOC_CLUSTERS > 16 ? 16 : PREALLOC_CLUSTERS;
reg [4:0] run_count;
reg [24:0] run_last;
reg [6:0] run_index, spare_index, edit_index;
reg has_spare;
wire [31:0] run_first={run_last[24:7],run_index};
wire [31:0] spare_first={run_last[24:7],spare_index};
wire [31:0] edit_cluster={run_last[24:7],edit_index};
reg prefetch, exhausted, trimming, patch_old_tail;
reg [7:0] data_sector;
reg [31:0] saved_payload;
reg use_saved_size, cluster_ended;
wire [31:0] payload=use_saved_size ? saved_payload : packed_payload;
reg [7:0] closing_error;
assign allow_samples=(state==AUDIO);
assign begin_file=(state==IDLE && launch);
assign sector_saved=(state==AUDIO_SAVED);
reg closing, extend_root;
localparam [2:0] OP_AUDIO_BLOCK=4, OP_AUDIO_END=5;
reg stream_open=0;
state_t pad_return;
reg [2:0] entry_no;
reg [4:0] field_no;
reg [7:0] out_byte;
reg [5:0] header_pos;
wire [7:0] header_byte;
rec_wav_header #(.SAMPLE_RATE_HZ(SAMPLE_RATE_HZ)) hdr(header_pos,payload,header_byte);

function automatic valid_cluster(input [31:0] c);
    valid_cluster=c>=2 && c<=cluster_max;
endfunction

function automatic [7:0] upper_ascii(input [7:0] c);
    upper_ascii=c>=8'h61 && c<=8'h7a ? c-8'h20 : c;
endfunction
function automatic [15:0] sum_byte(input [15:0] s,input [7:0] b);
    sum_byte={s[0],s[15:1]}+b;
endfunction
task automatic finish(input [7:0] code);
    begin error<=code; state<=FINISH; end
endtask
// A word in the synchronous control ROM contains a six-bit opcode and a
// nine-bit operand. Short sequences share one accumulator and one adder.
// FETCH reads the ROM, OPERAND reads scratch RAM, EXEC commits one operation.
localparam FETCH=0, OPERAND=1, EXEC=2, READ_WAIT=3, READ_BYTE=4, WAIT_SD=5, ALU_PREP=6, ALU_ADD=7;
reg [2:0] phase;
reg [8:0] pc, return_pc, ptr, main_addr=0;
reg [31:0] acc;
reg equal_flag, borrow_flag;
reg [1:0] byte_index, last_byte;
localparam [8:0] U_MOUNT=9'd0;
localparam [8:0] U_VOLUME=9'd3;
localparam [8:0] U_MBR=9'd14;
localparam [8:0] U_PART=9'd25;
localparam [8:0] U_EXTENT=9'd38;
localparam [8:0] U_GEOMETRY=9'd46;
localparam [8:0] U_CHECK_SIZE=9'd115;
localparam [8:0] U_VALID=9'd129;
localparam [8:0] U_INVALID=9'd134;
localparam [8:0] U_DIRTY=9'd135;
localparam [8:0] U_DIR_IO=9'd136;
localparam [8:0] U_MAP_IO=9'd142;
localparam [8:0] U_ZERO_IO=9'd148;
localparam [8:0] U_BOOT_NEXT=9'd154;
localparam [8:0] U_BOOT_SUM_IO=9'd157;
localparam [8:0] U_BASE_IO=9'd160;
localparam [8:0] U_ZERO_LBA_IO=9'd162;
localparam [8:0] U_FIRST_IO=9'd164;
localparam [8:0] U_DATA_IO=9'd168;
localparam [8:0] U_ENTRY_IO=9'd170;
localparam [8:0] U_FAT_TARGET_IO=9'd172;
localparam [8:0] U_FAT_RUN_IO=9'd174;
localparam [8:0] U_FAT_ISSUE=9'd175;
localparam [8:0] U_ADD_ISSUE=9'd178;
localparam [8:0] U_ISSUE=9'd179;
localparam [8:0] U_SWITCH_LBA=9'd181;
localparam [8:0] U_ENTRY=9'd186;
localparam [8:0] U_BITMAP=9'd198;
localparam [8:0] U_UPCASE=9'd202;
localparam [8:0] U_SYSTEM_CLUSTER=9'd206;
localparam [8:0] U_BITMAP_SIZE=9'd222;
localparam [8:0] U_SIZE_HI=9'd225;
localparam [8:0] U_STREAM=9'd229;
localparam [8:0] U_CHARACTER=9'd235;
localparam [8:0] U_FAT_WORD=9'd245;
localparam [5:0] I_LDI=6'd0;
localparam [5:0] I_LD=6'd1;
localparam [5:0] I_ST=6'd2;
localparam [5:0] I_ADD=6'd3;
localparam [5:0] I_ADDI=6'd4;
localparam [5:0] I_SUB=6'd5;
localparam [5:0] I_SUBI=6'd6;
localparam [5:0] I_CMP=6'd7;
localparam [5:0] I_CMPI=6'd8;
localparam [5:0] I_CMPK=6'd9;
localparam [5:0] I_MASK=6'd10;
localparam [5:0] I_SHL1=6'd11;
localparam [5:0] I_SHL2=6'd12;
localparam [5:0] I_SHL5=6'd13;
localparam [5:0] I_SHL8=6'd14;
localparam [5:0] I_SHR3=6'd15;
localparam [5:0] I_SHR7=6'd16;
localparam [5:0] I_SHR8=6'd17;
localparam [5:0] I_JMP=6'd18;
localparam [5:0] I_JE=6'd19;
localparam [5:0] I_JNE=6'd20;
localparam [5:0] I_JB=6'd21;
localparam [5:0] I_JA=6'd22;
localparam [5:0] I_JC=6'd23;
localparam [5:0] I_CALL=6'd24;
localparam [5:0] I_RET=6'd25;
localparam [5:0] I_ADDR=6'd26;
localparam [5:0] I_PTR=6'd27;
localparam [5:0] I_SKIP=6'd28;
localparam [5:0] I_RD8=6'd29;
localparam [5:0] I_RD16=6'd30;
localparam [5:0] I_RD32=6'd31;
localparam [5:0] I_IN=6'd32;
localparam [5:0] I_OUT=6'd33;
localparam [5:0] I_READ=6'd34;
localparam [5:0] I_ISSUE=6'd35;
localparam [5:0] I_EXIT=6'd36;
localparam [5:0] I_FAIL=6'd37;
localparam [8:0] R_BASE=9'd0;
localparam [8:0] R_PARTITION=9'd1;
localparam [8:0] R_TMP=9'd2;
localparam [8:0] R_VOLUME_LEN=9'd3;
localparam [8:0] R_FAT=9'd4;
localparam [8:0] R_FAT_LEN=9'd5;
localparam [8:0] R_HEAP=9'd6;
localparam [8:0] R_COUNT=9'd7;
localparam [8:0] R_ROOT=9'd8;
localparam [8:0] R_FLAGS=9'd9;
localparam [8:0] R_LAST_CLUSTER=9'd10;
localparam [8:0] R_BITMAP_BYTES=9'd11;
localparam [8:0] R_HEAP_BIAS=9'd12;
localparam [8:0] SRC_LAST_LBA=9'd0;
localparam [8:0] SRC_DIR=9'd1;
localparam [8:0] SRC_SECTOR_NO=9'd2;
localparam [8:0] SRC_BITMAP_CLUSTER=9'd3;
localparam [8:0] SRC_BITMAP_SECTOR=9'd4;
localparam [8:0] SRC_CANDIDATE_CLUSTER=9'd5;
localparam [8:0] SRC_BOOT_SECTOR=9'd6;
localparam [8:0] SRC_FIRST_CLUSTER=9'd7;
localparam [8:0] SRC_DATA_LBA=9'd8;
localparam [8:0] SRC_ENTRY_LBA=9'd9;
localparam [8:0] SRC_FAT_TARGET=9'd10;
localparam [8:0] SRC_RUN_LAST=9'd11;
localparam [8:0] SRC_TAIL_CLUSTER=9'd12;
localparam [8:0] SRC_SLOT=9'd13;
localparam [8:0] SRC_ENTRY_TYPE=9'd14;
localparam [8:0] SRC_CHAR_NO=9'd15;
localparam [8:0] DST_CLUSTER_MAX=9'd0;
localparam [8:0] DST_ROOT=9'd1;
localparam [8:0] DST_CLUSTERS=9'd2;
localparam [8:0] DST_DATA_LBA=9'd3;
localparam [8:0] DST_ENTRY_TYPE=9'd4;
localparam [8:0] DST_SYSTEM_CLUSTER=9'd5;
localparam [8:0] DST_DISK_LEN=9'd6;
localparam [8:0] DST_DISK_HASH=9'd7;
localparam [8:0] DST_FAT_NEXT=9'd8;
localparam [8:0] K_AA55=9'd0;
localparam [8:0] K_41465845=9'd1;
localparam [8:0] K_20202054=9'd2;
localparam [8:0] K_E619D30D=9'd3;
localparam [8:0] K_16CC=9'd4;

// Instructions are {opcode, immediate / register / jump target}.
reg [14:0] urom[0:511];
initial begin
    // mount
    urom[  0]={I_LDI, 9'd0};
    urom[  1]={I_ST, R_BASE};
    urom[  2]={I_ST, R_PARTITION};
    // volume
    urom[  3]={I_ADDR, 9'd510};
    urom[  4]={I_RD16, 9'd0};
    urom[  5]={I_CMPK, K_AA55};
    urom[  6]={I_JNE, U_INVALID};
    urom[  7]={I_ADDR, 9'd3};
    urom[  8]={I_RD32, 9'd0};
    urom[  9]={I_CMPK, K_41465845};
    urom[ 10]={I_JNE, U_MBR};
    urom[ 11]={I_RD32, 9'd0};
    urom[ 12]={I_CMPK, K_20202054};
    urom[ 13]={I_JE, U_GEOMETRY};
    // mbr
    urom[ 14]={I_LD, R_PARTITION};
    urom[ 15]={I_CMPI, 9'd0};
    urom[ 16]={I_JNE, U_INVALID};
    urom[ 17]={I_ADDR, 9'd450};
    urom[ 18]={I_RD8, 9'd0};
    urom[ 19]={I_CMPI, 9'd7};
    urom[ 20]={I_JE, U_PART};
    urom[ 21]={I_CMPI, 9'd11};
    urom[ 22]={I_JE, U_PART};
    urom[ 23]={I_CMPI, 9'd12};
    urom[ 24]={I_JNE, U_INVALID};
    // part
    urom[ 25]={I_ADDR, 9'd454};
    urom[ 26]={I_RD32, 9'd0};
    urom[ 27]={I_CMPI, 9'd0};
    urom[ 28]={I_JE, U_INVALID};
    urom[ 29]={I_ST, R_BASE};
    urom[ 30]={I_RD32, 9'd0};
    urom[ 31]={I_CMPI, 9'd0};
    urom[ 32]={I_JE, U_INVALID};
    urom[ 33]={I_ST, R_PARTITION};
    urom[ 34]={I_CALL, U_EXTENT};
    urom[ 35]={I_LD, R_BASE};
    urom[ 36]={I_READ, 9'd0};
    urom[ 37]={I_JMP, U_VOLUME};
    // extent
    urom[ 38]={I_SUBI, 9'd1};
    urom[ 39]={I_ADD, R_BASE};
    urom[ 40]={I_JC, U_INVALID};
    urom[ 41]={I_ST, R_TMP};
    urom[ 42]={I_IN, SRC_LAST_LBA};
    urom[ 43]={I_CMP, R_TMP};
    urom[ 44]={I_JB, U_INVALID};
    urom[ 45]={I_RET, 9'd0};
    // geometry
    urom[ 46]={I_ADDR, 9'd72};
    urom[ 47]={I_RD32, 9'd0};
    urom[ 48]={I_CMPI, 9'd0};
    urom[ 49]={I_JE, U_INVALID};
    urom[ 50]={I_ST, R_VOLUME_LEN};
    urom[ 51]={I_RD32, 9'd0};
    urom[ 52]={I_CMPI, 9'd0};
    urom[ 53]={I_JNE, U_INVALID};
    urom[ 54]={I_RD32, 9'd0};
    urom[ 55]={I_ST, R_FAT};
    urom[ 56]={I_RD32, 9'd0};
    urom[ 57]={I_ST, R_FAT_LEN};
    urom[ 58]={I_RD32, 9'd0};
    urom[ 59]={I_ST, R_HEAP};
    urom[ 60]={I_RD32, 9'd0};
    urom[ 61]={I_CMPI, 9'd0};
    urom[ 62]={I_JE, U_INVALID};
    urom[ 63]={I_ST, R_COUNT};
    urom[ 64]={I_RD32, 9'd0};
    urom[ 65]={I_ST, R_ROOT};
    urom[ 66]={I_ADDR, 9'd104};
    urom[ 67]={I_RD16, 9'd0};
    urom[ 68]={I_CMPI, 9'd256};
    urom[ 69]={I_JNE, U_INVALID};
    urom[ 70]={I_RD16, 9'd0};
    urom[ 71]={I_ST, R_FLAGS};
    urom[ 72]={I_RD8, 9'd0};
    urom[ 73]={I_CMPI, 9'd9};
    urom[ 74]={I_JNE, U_INVALID};
    urom[ 75]={I_RD8, 9'd0};
    urom[ 76]={I_CMPI, 9'd8};
    urom[ 77]={I_JNE, U_INVALID};
    urom[ 78]={I_RD8, 9'd0};
    urom[ 79]={I_CMPI, 9'd1};
    urom[ 80]={I_JNE, U_INVALID};
    urom[ 81]={I_LD, R_FAT};
    urom[ 82]={I_CMPI, 9'd24};
    urom[ 83]={I_JB, U_INVALID};
    urom[ 84]={I_ADD, R_FAT_LEN};
    urom[ 85]={I_JC, U_INVALID};
    urom[ 86]={I_CMP, R_HEAP};
    urom[ 87]={I_JA, U_INVALID};
    urom[ 88]={I_LD, R_VOLUME_LEN};
    urom[ 89]={I_SUB, R_HEAP};
    urom[ 90]={I_JB, U_INVALID};
    urom[ 91]={I_SHR8, 9'd0};
    urom[ 92]={I_CMP, R_COUNT};
    urom[ 93]={I_JB, U_INVALID};
    urom[ 94]={I_LD, R_COUNT};
    urom[ 95]={I_ADDI, 9'd1};
    urom[ 96]={I_ST, R_LAST_CLUSTER};
    urom[ 97]={I_OUT, DST_CLUSTER_MAX};
    urom[ 98]={I_ADDI, 9'd128};
    urom[ 99]={I_SHR7, 9'd0};
    urom[100]={I_CMP, R_FAT_LEN};
    urom[101]={I_JA, U_INVALID};
    urom[102]={I_LD, R_ROOT};
    urom[103]={I_CALL, U_VALID};
    urom[104]={I_OUT, DST_ROOT};
    urom[105]={I_LD, R_COUNT};
    urom[106]={I_OUT, DST_CLUSTERS};
    urom[107]={I_ADDI, 9'd7};
    urom[108]={I_SHR3, 9'd0};
    urom[109]={I_ST, R_BITMAP_BYTES};
    urom[110]={I_LD, R_PARTITION};
    urom[111]={I_CMPI, 9'd0};
    urom[112]={I_JE, U_CHECK_SIZE};
    urom[113]={I_CMP, R_VOLUME_LEN};
    urom[114]={I_JB, U_INVALID};
    // check_size
    urom[115]={I_LD, R_VOLUME_LEN};
    urom[116]={I_CALL, U_EXTENT};
    urom[117]={I_LD, R_FLAGS};
    urom[118]={I_CMPI, 9'd0};
    urom[119]={I_JNE, U_DIRTY};
    urom[120]={I_LD, R_HEAP};
    urom[121]={I_ADD, R_BASE};
    urom[122]={I_SUBI, 9'd256};
    urom[123]={I_SUBI, 9'd256};
    urom[124]={I_ST, R_HEAP_BIAS};
    urom[125]={I_LD, R_FAT};
    urom[126]={I_ADD, R_BASE};
    urom[127]={I_ST, R_FAT};
    urom[128]={I_EXIT, 9'd0};
    // valid
    urom[129]={I_CMPI, 9'd2};
    urom[130]={I_JB, U_INVALID};
    urom[131]={I_CMP, R_LAST_CLUSTER};
    urom[132]={I_JA, U_INVALID};
    urom[133]={I_RET, 9'd0};
    // invalid
    urom[134]={I_FAIL, 9'd16};
    // dirty
    urom[135]={I_FAIL, 9'd17};
    // dir_io
    urom[136]={I_IN, SRC_DIR};
    urom[137]={I_SHL8, 9'd0};
    urom[138]={I_ADD, R_HEAP_BIAS};
    urom[139]={I_ST, R_TMP};
    urom[140]={I_IN, SRC_SECTOR_NO};
    urom[141]={I_JMP, U_ADD_ISSUE};
    // map_io
    urom[142]={I_IN, SRC_BITMAP_CLUSTER};
    urom[143]={I_SHL8, 9'd0};
    urom[144]={I_ADD, R_HEAP_BIAS};
    urom[145]={I_ST, R_TMP};
    urom[146]={I_IN, SRC_BITMAP_SECTOR};
    urom[147]={I_JMP, U_ADD_ISSUE};
    // zero_io
    urom[148]={I_IN, SRC_CANDIDATE_CLUSTER};
    urom[149]={I_SHL8, 9'd0};
    urom[150]={I_ADD, R_HEAP_BIAS};
    urom[151]={I_ST, R_TMP};
    urom[152]={I_IN, SRC_SECTOR_NO};
    urom[153]={I_JMP, U_ADD_ISSUE};
    // boot_next
    urom[154]={I_IN, SRC_BOOT_SECTOR};
    urom[155]={I_ADD, R_BASE};
    urom[156]={I_JMP, U_ISSUE};
    // boot_sum_io
    urom[157]={I_LDI, 9'd11};
    urom[158]={I_ADD, R_BASE};
    urom[159]={I_JMP, U_ISSUE};
    // base_io
    urom[160]={I_LD, R_BASE};
    urom[161]={I_JMP, U_ISSUE};
    // zero_lba_io
    urom[162]={I_LDI, 9'd0};
    urom[163]={I_JMP, U_ISSUE};
    // first_io
    urom[164]={I_IN, SRC_FIRST_CLUSTER};
    urom[165]={I_SHL8, 9'd0};
    urom[166]={I_ADD, R_HEAP_BIAS};
    urom[167]={I_JMP, U_ISSUE};
    // data_io
    urom[168]={I_IN, SRC_DATA_LBA};
    urom[169]={I_JMP, U_ISSUE};
    // entry_io
    urom[170]={I_IN, SRC_ENTRY_LBA};
    urom[171]={I_JMP, U_ISSUE};
    // fat_target_io
    urom[172]={I_IN, SRC_FAT_TARGET};
    urom[173]={I_JMP, U_FAT_ISSUE};
    // fat_run_io
    urom[174]={I_IN, SRC_RUN_LAST};
    // fat_issue
    urom[175]={I_SHR7, 9'd0};
    urom[176]={I_ADD, R_FAT};
    urom[177]={I_JMP, U_ISSUE};
    // add_issue
    urom[178]={I_ADD, R_TMP};
    // issue
    urom[179]={I_ISSUE, 9'd0};
    urom[180]={I_EXIT, 9'd0};
    // switch_lba
    urom[181]={I_IN, SRC_TAIL_CLUSTER};
    urom[182]={I_SHL8, 9'd0};
    urom[183]={I_ADD, R_HEAP_BIAS};
    urom[184]={I_OUT, DST_DATA_LBA};
    urom[185]={I_EXIT, 9'd0};
    // entry
    urom[186]={I_IN, SRC_SLOT};
    urom[187]={I_SHL5, 9'd0};
    urom[188]={I_PTR, 9'd0};
    urom[189]={I_RD8, 9'd0};
    urom[190]={I_OUT, DST_ENTRY_TYPE};
    urom[191]={I_CMPI, 9'd129};
    urom[192]={I_JE, U_BITMAP};
    urom[193]={I_CMPI, 9'd130};
    urom[194]={I_JE, U_UPCASE};
    urom[195]={I_CMPI, 9'd192};
    urom[196]={I_JE, U_STREAM};
    urom[197]={I_EXIT, 9'd0};
    // bitmap
    urom[198]={I_RD8, 9'd0};
    urom[199]={I_CMPI, 9'd0};
    urom[200]={I_JNE, U_INVALID};
    urom[201]={I_JMP, U_SYSTEM_CLUSTER};
    // upcase
    urom[202]={I_SKIP, 9'd3};
    urom[203]={I_RD32, 9'd0};
    urom[204]={I_CMPK, K_E619D30D};
    urom[205]={I_JNE, U_INVALID};
    // system_cluster
    urom[206]={I_IN, SRC_SLOT};
    urom[207]={I_SHL5, 9'd0};
    urom[208]={I_ADDI, 9'd20};
    urom[209]={I_PTR, 9'd0};
    urom[210]={I_RD32, 9'd0};
    urom[211]={I_CALL, U_VALID};
    urom[212]={I_OUT, DST_SYSTEM_CLUSTER};
    urom[213]={I_RD32, 9'd0};
    urom[214]={I_ST, R_TMP};
    urom[215]={I_IN, SRC_ENTRY_TYPE};
    urom[216]={I_CMPI, 9'd129};
    urom[217]={I_JE, U_BITMAP_SIZE};
    urom[218]={I_LD, R_TMP};
    urom[219]={I_CMPK, K_16CC};
    urom[220]={I_JNE, U_INVALID};
    urom[221]={I_JMP, U_SIZE_HI};
    // bitmap_size
    urom[222]={I_LD, R_TMP};
    urom[223]={I_CMP, R_BITMAP_BYTES};
    urom[224]={I_JNE, U_INVALID};
    // size_hi
    urom[225]={I_RD32, 9'd0};
    urom[226]={I_CMPI, 9'd0};
    urom[227]={I_JNE, U_INVALID};
    urom[228]={I_EXIT, 9'd0};
    // stream
    urom[229]={I_SKIP, 9'd2};
    urom[230]={I_RD8, 9'd0};
    urom[231]={I_OUT, DST_DISK_LEN};
    urom[232]={I_RD16, 9'd0};
    urom[233]={I_OUT, DST_DISK_HASH};
    urom[234]={I_EXIT, 9'd0};
    // character
    urom[235]={I_IN, SRC_SLOT};
    urom[236]={I_SHL5, 9'd0};
    urom[237]={I_ST, R_TMP};
    urom[238]={I_IN, SRC_CHAR_NO};
    urom[239]={I_SHL1, 9'd0};
    urom[240]={I_ADDI, 9'd2};
    urom[241]={I_ADD, R_TMP};
    urom[242]={I_PTR, 9'd0};
    urom[243]={I_RD16, 9'd0};
    urom[244]={I_EXIT, 9'd0};
    // fat_word
    urom[245]={I_IN, SRC_FAT_TARGET};
    urom[246]={I_MASK, 9'd127};
    urom[247]={I_SHL2, 9'd0};
    urom[248]={I_PTR, 9'd0};
    urom[249]={I_RD32, 9'd0};
    urom[250]={I_OUT, DST_FAT_NEXT};
    urom[251]={I_EXIT, 9'd0};
end
reg [14:0] instruction;
reg [31:0] scratch[0:15], operand;
wire [5:0] opcode=instruction[14:9];
wire [8:0] arg=instruction[8:0];
// The synchronous operand read is complete before EXEC.
always @(posedge clk) begin
    instruction<=urom[pc];
    operand<=scratch[instruction[3:0]];
    if(state==MICRO && phase==EXEC && opcode==I_ST)
        scratch[instruction[3:0]]<=acc;
end
assign addr=(state==MICRO && !we) ? ptr : main_addr;
reg [31:0] immediate_constant, external_value;
always @* begin
    case(arg)
        K_AA55: immediate_constant=32'h0000aa55;
        K_41465845: immediate_constant=32'h41465845;
        K_20202054: immediate_constant=32'h20202054;
        K_E619D30D: immediate_constant=32'he619d30d;
        K_16CC: immediate_constant=32'h000016cc;
        default: immediate_constant=0;
    endcase
    case(arg)
        SRC_LAST_LBA: external_value=last_lba;
        SRC_DIR: external_value=dir;
        SRC_SECTOR_NO: external_value=sector_no;
        SRC_BITMAP_CLUSTER: external_value=bitmap_cluster;
        SRC_BITMAP_SECTOR: external_value=bitmap_sector;
        SRC_CANDIDATE_CLUSTER: external_value=candidate_cluster;
        SRC_BOOT_SECTOR: external_value=boot_sector;
        SRC_FIRST_CLUSTER: external_value=first_cluster;
        SRC_DATA_LBA: external_value=data_lba;
        SRC_ENTRY_LBA: external_value=entry_lba[entry_no];
        SRC_FAT_TARGET: external_value=fat_target;
        SRC_RUN_LAST: external_value=run_last;
        SRC_TAIL_CLUSTER: external_value=tail_cluster;
        SRC_SLOT: external_value=slot;
        SRC_ENTRY_TYPE: external_value=entry_type;
        SRC_CHAR_NO: external_value=char_no;
        default: external_value=0;
    endcase
end
wire immediate_op=opcode==I_ADDI || opcode==I_SUBI || opcode==I_CMPI;
wire [31:0] alu_b=immediate_op ? {23'd0,arg} : opcode==I_CMPK ? immediate_constant : operand;
wire subtract=opcode==I_SUB || opcode==I_SUBI || opcode==I_CMP || opcode==I_CMPI || opcode==I_CMPK;
reg [31:0] alu_rhs;
reg [32:0] alu_result;
reg alu_carry;

task automatic micro(input [8:0] routine,input state_t ret);
    begin pc<=routine; phase<=FETCH; resume_state<=ret; state<=MICRO; end
endtask
task automatic io(input [2:0] op,input [8:0] routine,input logic ram_bank,input state_t ret);
    begin sd_op<=op; bank<=ram_bank; micro(routine,ret); end
endtask
// Release CMD25 before changing cluster, touching metadata or patching the WAV.
task automatic leave_stream(input state_t next_state);
    if(USE_CMD25 && stream_open) begin
        stream_open<=0;
        io(OP_AUDIO_END,U_ZERO_LBA_IO,1,next_state);
    end else state<=next_state;
endtask
task automatic fat(input [31:0] target,input logic edit_entry,input [31:0] value,input state_t ret);
    begin fat_target<=target; fat_edit<=edit_entry; fat_value<=value;
        fat_return<=ret; state<=FAT_READ; end
endtask
wire [11:0] trim_bit=edit_cluster[11:0]-12'd2;
wire [31:0] run_fat_value=trimming ? 0 : edit_cluster==tail_cluster ? run_first :
                          edit_cluster==run_last ? 32'hffffffff : {7'b0,run_last[24:7],(edit_index+7'd1)};
wire [31:0] file_first_cluster=first_cluster;
wire [31:0] file_size=payload+32'd44;
wire [5:0] emit_pos=(entry_no==2 ? 6'd0 : entry_no==3 ? 6'd15 : 6'd30)
                    + {2'b00,field_no[4:1]}-6'd1;
// Separate byte address, 34:1 mux, ASCII fold and consumer.
reg [5:0] input_index;
reg [7:0] name_byte, name_upper, encoded_byte;
reg char_match, emit_write;
state_t name_return;
task automatic fetch_name(input [5:0] pos, input state_t dest);
    begin input_index<=pos; name_return<=dest; state<=NAME_READ; end
endtask

// input_index counts bytes from the right, independent of prefix length.
// The MCU supplies UTC. YY denotes 2000..2099 (no century exception).
// Keep the start time through finalization. A missing or invalid stamp
// leaves the file recordable with the original 1980-01-01 fallback.
reg [6:0] stamp_year;
reg [3:0] stamp_month;
reg [4:0] stamp_day, stamp_hour;
reg [5:0] stamp_min, stamp_sec;
reg [6:0] stamp_tens;
reg stamp_ok;
wire stamp_digit = name_byte >= "0" && name_byte <= "9";
wire [6:0] stamp_pair = stamp_tens + {3'b0,name_byte[3:0]};
wire [4:0] stamp_days = stamp_month==2 ?
    (stamp_year[1:0]==0 ? 5'd29 : 5'd28) :
    (stamp_month==4 || stamp_month==6 || stamp_month==9 || stamp_month==11)
    ? 5'd30 : 5'd31;
wire [31:0] start_stamp = stamp_ok ?
    {stamp_year,stamp_month,stamp_day,stamp_hour,stamp_min,stamp_sec[5:1]} :
    32'h00210000;

always @(posedge clk) begin
    if(state==PREP_USE) stamp_ok <= (name_pos>=21);
    else if(state==HASH_USE) begin
        case(input_index)
            21,18,15,11,8,5: begin
                stamp_tens <= {name_byte[3:0],3'b000} + {2'b0,name_byte[3:0],1'b0};
                if(!stamp_digit) stamp_ok<=0;
            end
            20: begin
                stamp_day<=stamp_pair[4:0];
                if(!stamp_digit || stamp_pair==0 || stamp_pair>31) stamp_ok<=0;
            end
            17: begin
                stamp_month<=stamp_pair[3:0];
                if(!stamp_digit || stamp_pair==0 || stamp_pair>12) stamp_ok<=0;
            end
            14: begin
                stamp_year<=stamp_pair+7'd20;
                if(!stamp_digit) stamp_ok<=0;
            end
            10: begin
                stamp_hour<=stamp_pair[4:0];
                if(!stamp_digit || stamp_pair>23) stamp_ok<=0;
            end
            7,4: begin
                if(input_index==7) stamp_min<=stamp_pair[5:0];
                else stamp_sec<=stamp_pair[5:0];
                if(!stamp_digit || stamp_pair>59) stamp_ok<=0;
            end
            19,16: if(name_byte!="_" && name_byte!="-") stamp_ok<=0;
            13: if(name_byte!=",") stamp_ok<=0;
            12: if(name_byte!=" " || stamp_day>stamp_days) stamp_ok<=0;
            9,6: if(name_byte!="-") stamp_ok<=0;
            3: if(name_byte!=".") stamp_ok<=0;
            2: if(name_upper!="W") stamp_ok<=0;
            1: if(name_upper!="A") stamp_ok<=0;
            0: if(name_upper!="V") stamp_ok<=0;
            default: ;
        endcase
    end
end
always @* begin
    out_byte=0;
    case(entry_no)
        0: case(field_no)
            0: out_byte=8'h85;
            1: out_byte=needed-1'b1;
            2: out_byte=set_sum[7:0];
            3: out_byte=set_sum[15:8];
            4: out_byte=8'h20;
            // Creation, modification and access all refer to recording start.
            8,12,16: out_byte=start_stamp[7:0];
            9,13,17: out_byte=start_stamp[15:8];
            10,14,18: out_byte=start_stamp[23:16];
            11,15,19: out_byte=start_stamp[31:24];
            // Only creation and modification have 10 ms increments.
            20,21: out_byte=(stamp_ok && stamp_sec[0]) ? 8'd100 : 8'd0;
            22,23,24: out_byte=stamp_ok ? 8'h80 : 8'h00; // UTC+00:00
            default: out_byte=0;
        endcase
        1: case(field_no)
            0: out_byte=8'hc0;
            1: out_byte=1; // AllocationPossible, file uses a FAT chain.
            3: out_byte=name_len;
            4: out_byte=name_hash[7:0];
            5: out_byte=name_hash[15:8];
            8,9,10,11,24,25,26,27: out_byte=file_size[{field_no[1:0],3'b000}+:8];
            20,21,22,23: out_byte=file_first_cluster[{field_no[1:0],3'b000}+:8];
            default: out_byte=0;
        endcase
        default: if(field_no==0) out_byte=8'hc1;
            else if(!field_no[0] && emit_pos<name_len) out_byte=name_byte;
    endcase
end
always @(posedge clk) begin
    we<=0; sd_req<=0; opened<=0; done<=0;
    case(state)
    IDLE: if(launch) begin
        stream_open<=0; action<=mode; error<=0; closing_error<=0;
        prefetch<=0; exhausted<=0; has_spare<=0; trimming<=0;
        extend_root<=0; use_saved_size<=0; cluster_ended<=0; saved_payload<=0; first_cluster<=0; tail_cluster<=0; closing<=0;
        bitmap_first<=0; found_upcase<=0; candidate<=0; expect_stream<=0;
        if(mode==2) io(3,U_ZERO_LBA_IO,0,FINISH); else io(0,U_ZERO_LBA_IO,0,INIT_OK);
    end
    MICRO: case(phase)
        FETCH: phase<=OPERAND;
        // Keep pc unchanged until EXEC so instruction and arg stay valid.
        OPERAND: case(opcode)
            I_ADD,I_ADDI,I_SUB,I_SUBI,I_CMP,I_CMPI,I_CMPK: phase<=ALU_PREP;
            default: phase<=EXEC;
        endcase
        ALU_PREP: begin
            alu_rhs<=alu_b^{32{subtract}};
            alu_carry<=subtract;
            phase<=ALU_ADD;
        end
        ALU_ADD: begin
            alu_result<={1'b0,acc}+{1'b0,alu_rhs}+{32'd0,alu_carry};
            phase<=EXEC;
        end
        EXEC: begin
            pc<=pc+1'b1;
            phase<=FETCH;
            case(opcode)
                I_LDI: acc<=arg;
                I_LD: acc<=operand;
                I_ST: ; // Scratch write is clocked above.
                I_IN: acc<=external_value;
                I_OUT: case(arg)
                    DST_CLUSTER_MAX: cluster_max<=acc;
                    DST_ROOT: root<=acc;
                    DST_CLUSTERS: clusters<=acc;
                    DST_DATA_LBA: data_lba<=acc;
                    DST_ENTRY_TYPE: entry_type<=acc;
                    DST_SYSTEM_CLUSTER: system_cluster<=acc;
                    DST_DISK_LEN: disk_len<=acc;
                    DST_DISK_HASH: disk_hash<=acc;
                    DST_FAT_NEXT: fat_next<=acc;
                endcase
                I_ADD,I_ADDI,I_SUB,I_SUBI,I_CMP,I_CMPI,I_CMPK: begin
                    equal_flag<=alu_result[31:0]==0;
                    borrow_flag<=alu_result[32]^alu_carry;
                    if(opcode==I_ADD || opcode==I_ADDI || opcode==I_SUB || opcode==I_SUBI)
                        acc<=alu_result[31:0];
                end
                I_MASK: acc<=acc & arg;
                I_SHL1: acc<=acc<<1;
                I_SHL2: acc<=acc<<2;
                I_SHL5: acc<=acc<<5;
                I_SHL8: acc<=acc<<8;
                I_SHR3: acc<=acc>>3;
                I_SHR7: acc<=acc>>7;
                I_SHR8: acc<=acc>>8;
                I_JMP: pc<=arg;
                I_JE: if(equal_flag) pc<=arg;
                I_JNE: if(!equal_flag) pc<=arg;
                I_JB,I_JC: if(borrow_flag) pc<=arg;
                I_JA: if(!borrow_flag && !equal_flag) pc<=arg;
                I_CALL: begin return_pc<=pc+1'b1; pc<=arg; end
                I_RET: pc<=return_pc;
                I_ADDR: ptr<=arg;
                I_PTR: ptr<=acc[8:0];
                I_SKIP: ptr<=ptr+arg;
                I_RD8,I_RD16,I_RD32: begin
                    acc<=0; byte_index<=0;
                    last_byte<=opcode==I_RD8 ? 0 : opcode==I_RD16 ? 1 : 3;
                    phase<=READ_WAIT;
                end
                I_READ,I_ISSUE: begin
                    if(opcode==I_READ) begin sd_op<=1; bank<=0; end
                    lba<=acc; sd_req<=1; sd_owns_ram<=1; phase<=WAIT_SD;
                end
                I_EXIT: state<=resume_state;
                I_FAIL: finish(arg[7:0]);
                default: finish(8'h15);
            endcase
        end
        READ_WAIT: phase<=READ_BYTE;
        READ_BYTE: begin
            acc[{byte_index,3'b000}+:8]<=rd;
            ptr<=ptr+1'b1;
            byte_index<=byte_index+1'b1;
            phase<=byte_index==last_byte ? FETCH : READ_WAIT;
        end
        WAIT_SD: if(sd_done) begin
            sd_owns_ram<=0;
            if(sd_error!=0) finish(sd_error);
            else if(action==0 && cancel_probe) finish(0);
            else phase<=FETCH;
        end
        default: finish(8'h15);
    endcase
    FINISH: begin done<=1; state<=IDLE; end
    INIT_OK: io(1,U_ZERO_LBA_IO,0,BOOT);
    BOOT: micro(U_MOUNT,MOUNT_OK);
    MOUNT_OK: begin boot_sum<=0; boot_sector<=0; state<=CHECK_BOOT; end
    CHECK_BOOT: begin main_addr<=0; offset<=0; state<=CHECK_BYTE; end
    CHECK_BYTE: state<=CHECK_NEXT;
    CHECK_NEXT: begin
        if(boot_sector!=0 || (offset!=106 && offset!=107 && offset!=112))
            boot_sum<={boot_sum[0],boot_sum[31:1]}+rd;
        if(offset!=511) begin offset<=offset+1'b1; main_addr<=offset+1'b1; state<=CHECK_BYTE; end
        else if(boot_sector==10) io(1,U_BOOT_SUM_IO,0,CHECK_SUM);
        else begin boot_sector<=boot_sector+1'b1; io(1,U_BOOT_NEXT,0,CHECK_BOOT); end
    end
    CHECK_SUM: begin offset<=0; main_addr<=0; state<=CHECK_WAIT; end
    CHECK_WAIT: state<=CHECK_WORD;
    CHECK_WORD: if(rd!=boot_sum[{offset[1:0],3'b000}+:8]) finish(8'h10);
        else if(offset==511) begin name_pos<=33; state<=PREP_NAME; end
        else begin offset<=offset+1'b1; main_addr<=offset+1'b1; state<=CHECK_WAIT; end
    NAME_READ: begin name_byte<=filename[{input_index,3'b000}+:8]; state<=NAME_FOLD; end
    NAME_FOLD: begin name_upper<=upper_ascii(name_byte); state<=name_return; end
    PREP_NAME: fetch_name(name_pos,PREP_USE);
    PREP_USE: if(action==0) begin needed<=3; name_len<=0; state<=ROOT_BEGIN; end
        else if(name_byte!=0 || name_pos==0) begin
            name_len<=name_pos+1'b1; needed<=name_pos<15 ? 3 : name_pos<30 ? 4 : 5;
            name_pos<=0; name_hash<=0; state<=HASH_NAME; end
        else begin name_pos<=name_pos-1'b1; state<=PREP_NAME; end
    HASH_NAME: fetch_name(name_len-1'b1-name_pos,HASH_USE);
    HASH_USE: begin
        name_hash<=sum_byte(sum_byte(name_hash,name_upper),0);
        if(name_pos+1==name_len) state<=ROOT_BEGIN; else begin name_pos<=name_pos+1'b1; state<=HASH_NAME; end
    end
    ROOT_BEGIN: begin dir<=root; dir_budget<=clusters; sector_no<=0;
        slot<=0; free_count<=0; state<=DIR_READ; end
    DIR_READ: io(1,U_DIR_IO,0,DIR_ENTRY);
    DIR_ENTRY: micro(U_ENTRY,DIR_DECODE);
    DIR_DECODE: begin
        state<=DIR_NEXT;
        if(!entry_type[7]) begin
            candidate<=0; expect_stream<=0;
            if(free_count<needed) begin entry_lba[free_count]<=lba;
                entry_slot[free_count]<=slot; free_count<=free_count+1'b1; end
            if(entry_type==0 && (free_count>=needed || free_count+1==needed)) state<=DIR_END;
        end else begin
            if(free_count<needed) free_count<=0;
            case(entry_type)
            8'h81: begin
                if(bitmap_first!=0) finish(8'h10);
                else bitmap_first<=system_cluster;
            end
            8'h82: begin
                if(found_upcase) finish(8'h10);
                else found_upcase<=1;
            end
            8'h85: begin candidate<=0; expect_stream<=1; end
            8'hc0: begin candidate<=expect_stream && action==1 && disk_len==name_len &&
                    disk_hash==name_hash; name_pos<=0; expect_stream<=0; end
            8'hc1: if(candidate) begin char_no<=0; state<=DIR_COMPARE; end
            default: begin candidate<=0; expect_stream<=0; end
            endcase
        end
    end
    DIR_COMPARE: fetch_name(name_len-1'b1-name_pos,CHAR_READ);
    CHAR_READ: micro(U_CHARACTER,CHAR_WORD);
    CHAR_WORD: begin
        char_match<=acc[15:8]==0 && upper_ascii(acc[7:0])==name_upper;
        state<=CHAR_TEST;
    end
    CHAR_TEST: if(!char_match) begin
        candidate<=0; state<=DIR_NEXT; end
        else if(name_pos+1==name_len) finish(8'h13);
        else begin name_pos<=name_pos+1'b1; char_no<=char_no+1'b1;
            if(char_no==14) state<=DIR_NEXT; else state<=DIR_COMPARE; end
    DIR_NEXT: if(slot!=15) begin slot<=slot+1'b1; state<=DIR_ENTRY; end
        else begin slot<=0; sector_no<=sector_no+1'b1;
            if(sector_no==255) state<=DIR_LINK; else state<=DIR_READ; end
    DIR_LINK: fat(dir,0,0,DIR_LINKED);
    DIR_LINKED: if(fat_next==32'hffffffff) state<=DIR_END;
        else if(!valid_cluster(fat_next) || dir_budget<=1) finish(8'h15);
        else begin dir<=fat_next; dir_budget<=dir_budget-1'b1; state<=DIR_READ; end
    DIR_END: if(bitmap_first==0 || !found_upcase) finish(8'h10);
        else if(action==0) finish(0);
        else begin extend_root<=free_count<needed; bitmap_cluster<=bitmap_first; bitmap_sector<=0; map_offset<=0;
            bit_no<=0; candidate_cluster<=2; state<=MARK_DIRTY; end
    MARK_DIRTY: begin volume_dirty<=1; flag_return<=ALLOC_BEGIN; io(1,U_BASE_IO,0,FLAGS_READ); end
    FLAGS_READ: begin main_addr<=106; wd<={6'b0,volume_dirty,1'b0}; we<=1; state<=FLAGS_WRITE; end
    FLAGS_WRITE: begin main_addr<=112; wd<=8'hff; we<=1; state<=FLAGS_FLUSH; end
    FLAGS_FLUSH: io(2,U_BASE_IO,0,flag_return);
    ALLOC_BEGIN: begin run_count<=0; state<=MAP_READ; end
    MAP_READ: io(1,U_MAP_IO,0,MAP_ADDR);
    MAP_ADDR: begin main_addr<=map_offset; state<=MAP_BYTE; end
    MAP_BYTE: state<=MAP_BIT;
    MAP_BIT: begin map_byte<=rd; state<=MAP_NEXT; end
    NO_SPACE: begin
            if(prefetch) begin prefetch<=0; exhausted<=1; bank<=1; state<=AUDIO; end
            else if(first_cluster==0) begin closing_error<=8'h14; state<=CLEAN; end
            else begin closing_error<=8'h14; use_saved_size<=1; state<=CLOSE_HEADER; end
        end
    MAP_NEXT: if(!valid_cluster(candidate_cluster)) state<=NO_SPACE;
        else if(!map_byte[bit_no]) begin
            if(extend_root) begin
                main_addr<=map_offset; wd<=map_byte | (8'b1<<bit_no); we<=1; state<=MAP_WRITE;
            end else state<=RUN_TAKE;
        end else if(run_count!=0) state<=MAP_WRITE;
        else begin
            candidate_cluster<=candidate_cluster+1'b1; bit_no<=bit_no+1'b1;
            if(bit_no==7) begin map_offset<=map_offset+1'b1;
                if(map_offset==511) begin bitmap_sector<=bitmap_sector+1'b1;
                    if(candidate_cluster>=cluster_max) state<=NO_SPACE;
                    else if(bitmap_sector==255) fat(bitmap_cluster,0,0,MAP_LINKED);
                    else state<=MAP_READ;
                end else state<=MAP_ADDR;
            end
        end
    MAP_LINKED: if(!valid_cluster(fat_next)) finish(8'h15);
        else begin bitmap_cluster<=fat_next; state<=MAP_READ; end
    RUN_TAKE: begin
        if(run_count==0) run_index<=candidate_cluster[6:0];
        run_last<=candidate_cluster; run_count<=run_count+1'b1;
        main_addr<=map_offset; wd<=map_byte | (8'b1<<bit_no); we<=1;
        map_byte<=map_byte | (8'b1<<bit_no); state<=RUN_NEXT;
    end
    RUN_NEXT: if(run_count>=RUN_LIMIT || candidate_cluster[6:0]==127 ||
            (map_offset==511 && bit_no==7) || candidate_cluster>=cluster_max)
        state<=MAP_WRITE;
        else begin
            candidate_cluster<=candidate_cluster+1'b1; bit_no<=bit_no+1'b1;
            if(bit_no==7) begin map_offset<=map_offset+1'b1; state<=MAP_ADDR; end
            else state<=MAP_NEXT;
        end
    MAP_WRITE: if(extend_root) io(2,U_MAP_IO,0,ALLOC_EOC);
        else io(2,U_MAP_IO,0,RUN_FAT_READ);
    RUN_FAT_READ: io(1,U_FAT_RUN_IO,0,RUN_FAT_INIT);
    RUN_FAT_INIT: begin
        patch_old_tail<=tail_cluster!=0 && tail_cluster[24:7]==run_first[31:7];
        edit_index<=run_index; byte_no<=0; state<=RUN_TAIL_LINK;
    end
    // Write every link in this sector RAM image before issuing one CMD24.
    RUN_TAIL_LINK: begin
        main_addr<={edit_cluster[6:0],byte_no[1:0]};
        wd<=run_fat_value[{byte_no[1:0],3'b0}+:8]; we<=1; byte_no<=byte_no+1'b1;
        if(byte_no[1:0]==3) begin
            if(edit_index!=run_last[6:0] && edit_cluster!=tail_cluster)
                edit_index<=edit_index+1'b1;
            else if(patch_old_tail) begin edit_index<=tail_cluster[6:0]; patch_old_tail<=0; end
            else state<=RUN_READY;
        end
    end
    RUN_READY: if(trimming) io(2,U_FAT_RUN_IO,0,TRIM_MAP);
        else io(2,U_FAT_RUN_IO,0,ALLOC_LINK);
    ALLOC_EOC: fat(candidate_cluster,1,32'hffffffff,ALLOC_LINK);
    ALLOC_LINK: if(extend_root) begin
            // Clear the new cluster before linking it into the visible root.
            offset<=0; sector_no<=0; bank<=0; state<=ROOT_ZERO;
        end else if(tail_cluster!=0 && tail_cluster[24:7]!=run_first[31:7])
            fat(tail_cluster,1,run_first,ALLOC_READY);
        else state<=ALLOC_READY;
    ROOT_ZERO: begin main_addr<=offset; wd<=0; we<=1; offset<=offset+1'b1;
        if(offset==511) state<=ROOT_ZERO_WRITE; end
    ROOT_ZERO_WRITE: io(2,U_ZERO_IO,0,ROOT_ZERO_NEXT);
    ROOT_ZERO_NEXT: if(sector_no==255) state<=ROOT_EXTEND;
        else begin sector_no<=sector_no+1'b1; state<=ROOT_ZERO_WRITE; end
    ROOT_EXTEND: fat(dir,1,candidate_cluster,ROOT_EXTENDED);
    ROOT_EXTENDED: begin dir<=candidate_cluster; sector_no<=0; slot<=0;
        extend_root<=0; state<=DIR_READ; end
    ALLOC_READY: begin
        spare_index<=run_index; has_spare<=1; bank<=1;
        if(prefetch) begin prefetch<=0; state<=AUDIO; end
        else state<=SWITCH_CLUSTER;
    end
    SWITCH_CLUSTER: begin
        tail_cluster<=spare_first; micro(U_SWITCH_LBA,SWITCH_DONE);
        has_spare<=spare_index!=run_last[6:0]; spare_index<=spare_index+1'b1;
        data_sector<=0; cluster_ended<=0; bank<=1;
        end
    SWITCH_DONE: begin
        if(first_cluster==0) begin first_cluster<=tail_cluster; header_pos<=0; state<=HEADER; end
        else state<=AUDIO_NEXT;
    end
    FAT_READ: io(1,U_FAT_TARGET_IO,0,FAT_WORD);
    FAT_WORD: if(!fat_edit) micro(U_FAT_WORD,FAT_UPDATE);
        else begin byte_no<=0; state<=FAT_WRITE; end
    FAT_UPDATE: state<=fat_return;
    FAT_WRITE: begin main_addr<={fat_target[6:0],byte_no[1:0]};
        wd<=fat_value[{byte_no[1:0],3'b0}+:8]; we<=1; byte_no<=byte_no+1'b1;
        if(byte_no==3) state<=FAT_FLUSH;
    end
    FAT_FLUSH: io(2,U_FAT_TARGET_IO,0,fat_return);
    HEADER: begin bank<=1; main_addr<=header_pos; wd<=header_byte; we<=1;
        header_pos<=header_pos+1'b1;
        if(header_pos==43) begin offset<=44; pad_return<=HEADER_FLUSH; state<=PAD_SECTOR; end
    end
    PAD_SECTOR: begin main_addr<=offset; wd<=0; we<=1; offset<=offset+1'b1;
        if(offset==511) state<=pad_return; end
    HEADER_FLUSH: io(2,U_FIRST_IO,1,HEADER_WRITTEN);
    HEADER_WRITTEN: state<=SET_BEGIN;
    AUDIO: if(!pcm_writing) begin
        if(fill==512) state<=AUDIO_NEXT;
        else if(size_limit && sample_valid) begin
            closing_error<=8'h18; closing<=1; state<=AUDIO_NEXT;
        end else if(stream_finished) begin
            closing<=1; if(overflow) closing_error<=8'h17;
            state<=AUDIO_NEXT;
        end else if(!sample_valid && RUN_LIMIT>1 && !has_spare && !exhausted && data_sector>=128) begin
            prefetch<=1; leave_stream(ALLOC_BEGIN);
        end
    end
    AUDIO_NEXT: if(fill==512 || (closing && fill!=0)) begin
            if(cluster_ended) begin
                if(has_spare) state<=SWITCH_CLUSTER;
                else if(exhausted) begin use_saved_size<=1; closing_error<=8'h14; state<=CLOSE_HEADER; end
                else state<=ALLOC_BEGIN;
            end
            else if(fill!=512) begin offset<=fill[8:0]; pad_return<=AUDIO_FLUSH; state<=PAD_SECTOR; end
            else state<=AUDIO_FLUSH;
        end else if(closing) leave_stream(CLOSE_HEADER);
        else state<=AUDIO;
    AUDIO_FLUSH: begin
        stream_open<=USE_CMD25;
        io(USE_CMD25 ? OP_AUDIO_BLOCK : 3'd2,U_DATA_IO,1,AUDIO_SAVED);
    end
    AUDIO_SAVED: begin cluster_ended<=(&data_sector); saved_payload<=payload;
        data_lba<=data_lba+1'b1; data_sector<=data_sector+1'b1;
        if(closing) leave_stream(CLOSE_HEADER);
        else if(&data_sector) leave_stream(AUDIO);
        else state<=AUDIO;
    end
    CLOSE_HEADER: begin closing<=1; header_pos<=0; io(1,U_FIRST_IO,1,CLOSE_PATCH); end
    CLOSE_PATCH: begin main_addr<=header_pos; wd<=header_byte; we<=1; header_pos<=header_pos+1'b1;
        if(header_pos==43) state<=CLOSE_DIR; end
    CLOSE_DIR: io(2,U_FIRST_IO,1,TRIM_START);
    TRIM_START: if(!has_spare) state<=SET_BEGIN;
        else begin trimming<=1; fat(tail_cluster,1,32'hffffffff,TRIM_FAT); end
    TRIM_FAT: begin edit_index<=spare_index; byte_no<=0; patch_old_tail<=0;
        io(1,U_FAT_RUN_IO,0,RUN_TAIL_LINK); end
    TRIM_MAP: begin edit_index<=spare_index; io(1,U_MAP_IO,0,TRIM_WAIT); end
    TRIM_WAIT: begin main_addr<=trim_bit[11:3]; state<=TRIM_BYTE; end
    TRIM_BYTE: state<=TRIM_NEXT;
    TRIM_NEXT: begin wd<=rd & ~(8'b1<<trim_bit[2:0]); we<=1;
        if(edit_cluster==run_last) state<=TRIM_FLUSH;
        else begin edit_index<=edit_index+1'b1; state<=TRIM_WAIT; end
    end
    TRIM_FLUSH: io(2,U_MAP_IO,0,SET_BEGIN);
    // Compute SetChecksum serially, then publish secondaries before the primary.
    SET_BEGIN: begin entry_no<=0; field_no<=0; set_sum<=0; state<=SET_BYTE; end
    SET_BYTE, SET_WRITE: begin
        emit_write<=state==SET_WRITE;
        fetch_name((entry_no>=2 && emit_pos<name_len) ?
                   name_len-1'b1-emit_pos : 6'd0, SET_ENCODE);
    end
    SET_ENCODE: begin
        encoded_byte<=out_byte;
        state<=emit_write ? SET_STORE : SET_SUM;
    end
    SET_SUM: begin
        state<=SET_BYTE;
        if(entry_no!=0 || (field_no!=2 && field_no!=3)) set_sum<=sum_byte(set_sum,encoded_byte);
        field_no<=field_no+1'b1;
        if(field_no==31) begin entry_no<=entry_no+1'b1;
            if(entry_no+1==needed) begin entry_no<=needed-1'b1; state<=SET_READ; end
        end
    end
    SET_READ: io(1,U_ENTRY_IO,0,SET_WRITE);
    SET_STORE: begin main_addr<={entry_slot[entry_no],field_no}; wd<=encoded_byte; we<=1;
        field_no<=field_no+1'b1; if(field_no==31) state<=SET_FLUSH; else state<=SET_WRITE; end
    SET_FLUSH: io(2,U_ENTRY_IO,0,SET_END);
    SET_END: if(entry_no!=0) begin entry_no<=entry_no-1'b1; state<=SET_READ; end
        else if(closing) state<=CLEAN;
        else begin bank<=1; opened<=1; state<=AUDIO; end
    CLEAN: begin volume_dirty<=0; flag_return<=CLEAN_DONE; io(1,U_BASE_IO,0,FLAGS_READ); end
    CLEAN_DONE: finish(closing_error);
    default: finish(8'h15);
    endcase
end
endmodule
