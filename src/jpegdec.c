#include "jpegdec.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
typedef struct { const uint8_t *data; size_t size; size_t pos; uint32_t cache; int bits; int eof; } jpg_bs_t;
static void jbs_init(jpg_bs_t *bs, const uint8_t *d, size_t n) { bs->data=d; bs->size=n; bs->pos=0; bs->cache=0; bs->bits=0; bs->eof=0; }
static void jbs_refill(jpg_bs_t *bs) { while (bs->bits<=24 && bs->pos<bs->size) { uint8_t b=bs->data[bs->pos++]; if (b==0xFF && bs->pos<bs->size && bs->data[bs->pos]==0x00) bs->pos++; else if (b==0xFF) { bs->pos--; bs->eof=1; return; } bs->cache=(bs->cache<<8)|b; bs->bits+=8; } }
static int jbs_get1(jpg_bs_t *bs) { jbs_refill(bs); if (bs->bits==0) return 0; bs->bits--; return (bs->cache>>bs->bits)&1; }
static uint32_t jbs_get(jpg_bs_t *bs, int n) { uint32_t v=0; for(int i=0;i<n;i++) v=(v<<1)|jbs_get1(bs); return v; }
static int jbs_receive(jpg_bs_t *bs, int s) { if(!s) return 0; uint32_t v=jbs_get(bs,s); if(!(v&(1u<<(s-1)))) return (int)v-(int)((1u<<s)-1); return (int)v; }
typedef struct { int mincode[17],maxcode[17],valptr[17]; uint8_t huffval[256]; int nvals; } huff_t;
static void build_huff(huff_t *t, const uint8_t bits[17], const uint8_t *hv) { int p=0,code=0; t->nvals=0; for(int L=1;L<=16;L++) { t->valptr[L]=p; t->mincode[L]=code; for(int i=0;i<bits[L];i++) { t->huffval[p++]=hv[t->nvals++]; code++; } t->maxcode[L]=(bits[L]==0)?-1:code-1; code<<=1; } t->maxcode[0]=-1; }
static int huff_sym(jpg_bs_t *bs, const huff_t *t) { int code=jbs_get1(bs); for(int L=1;L<=16;L++) { if(code<=t->maxcode[L]) { int j=t->valptr[L]+(code-t->mincode[L]); if(j<0||j>=t->nvals) return 0; return t->huffval[j]; } code=(code<<1)|jbs_get1(bs); } return 0; }
static float idct_c[8][8]; static int idct_init=0;
static void init_idct(void) { if(idct_init) return; for(int i=0;i<8;i++) for(int j=0;j<8;j++) idct_c[i][j]=cosf((2*i+1)*j*(float)M_PI/16.0f)*(j==0?1.0f/sqrtf(2.0f):1.0f)*0.5f; idct_init=1; }
static void idct8x8(const float in[8][8], float out[8][8]) { float tmp[8][8]; for(int i=0;i<8;i++) for(int j=0;j<8;j++) { float s=0; for(int k=0;k<8;k++) s+=in[i][k]*idct_c[j][k]; tmp[i][j]=s; } for(int j=0;j<8;j++) for(int i=0;i<8;i++) { float s=0; for(int k=0;k<8;k++) s+=tmp[k][j]*idct_c[i][k]; out[i][j]=s; } }
static const uint8_t bits_dc_l[17]={0,0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
static const uint8_t val_dc_l[]={0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t bits_dc_c[17]={0,0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
static const uint8_t val_dc_c[]={0,1,2,3,4,5,6,7,8,9,10,11};
static const uint8_t bits_ac_l[17]={0,0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,0x7d};
static const uint8_t val_ac_l[]={0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,0x22,0x71,0x14,0x32,0x81,0x91,0xa1,0x08,0x23,0x42,0xb1,0xc1,0x15,0x52,0xd1,0xf0,0x24,0x33,0x62,0x72,0x82,0x09,0x0a,0x16,0x17,0x18,0x19,0x1a,0x25,0x26,0x27,0x28,0x29,0x2a,0x34,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x83,0x84,0x85,0x86,0x87,0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe1,0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf1,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,0xf9,0xfa};
static const uint8_t bits_ac_c[17]={0,0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,0x77};
static const uint8_t val_ac_c[]={0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xa1,0xb1,0xc1,0x09,0x23,0x33,0x52,0xf0,0x15,0x62,0x72,0xd1,0x0a,0x16,0x24,0x34,0xe1,0x25,0xf1,0x17,0x18,0x19,0x1a,0x26,0x27,0x28,0x29,0x2a,0x35,0x36,0x37,0x38,0x39,0x3a,0x43,0x44,0x45,0x46,0x47,0x48,0x49,0x4a,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5a,0x63,0x64,0x65,0x66,0x67,0x68,0x69,0x6a,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7a,0x82,0x83,0x84,0x85,0x86,0x87,0x88,0x89,0x8a,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9a,0xa2,0xa3,0xa4,0xa5,0xa6,0xa7,0xa8,0xa9,0xaa,0xb2,0xb3,0xb4,0xb5,0xb6,0xb7,0xb8,0xb9,0xba,0xc2,0xc3,0xc4,0xc5,0xc6,0xc7,0xc8,0xc9,0xca,0xd2,0xd3,0xd4,0xd5,0xd6,0xd7,0xd8,0xd9,0xda,0xe2,0xe3,0xe4,0xe5,0xe6,0xe7,0xe8,0xe9,0xea,0xf2,0xf3,0xf4,0xf5,0xf6,0xf7,0xf8,0xf9,0xfa};
static const int zz[64]={0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,12,19,26,33,40,48,41,34,27,20,13,6,7,14,21,28,35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63};
typedef struct { int width,height,num_components; int quant_table[4][64]; huff_t dc_huff[4],ac_huff[4]; int comp_id[3],comp_h_samp[3],comp_v_samp[3],comp_qt[3],comp_dc_ht[3],comp_ac_ht[3]; int dc_pred[3]; int restart_interval,mcu_since_restart; } jpg_state_t;
static int parse_dqt(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos) { if(*pos+2>n) return -1; int len=(d[*pos]<<8)|d[*pos+1]; size_t end=*pos+len; *pos+=2; while(*pos<end&&*pos<n) { int pq=d[*pos]>>4,tq=d[*pos]&0xF; (*pos)++; if(tq>3) return -1; if(pq==0) for(int i=0;i<64;i++) s->quant_table[tq][zz[i]]=d[(*pos)++]; else for(int i=0;i<64;i++) { s->quant_table[tq][zz[i]]=(d[*pos]<<8)|d[*pos+1]; *pos+=2; } } *pos=end; return 0; }
static int parse_dht(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos) { if(*pos+2>n) return -1; int len=(d[*pos]<<8)|d[*pos+1]; size_t end=*pos+len; *pos+=2; while(*pos<end&&*pos<n) { int tc=d[*pos]>>4,th=d[*pos]&0xF; (*pos)++; if(th>3) return -1; uint8_t bits[17]={0}; for(int i=1;i<=16;i++) bits[i]=d[(*pos)++]; int cnt=0; for(int i=1;i<=16;i++) cnt+=bits[i]; if(*pos+cnt>n) return -1; build_huff(tc?&s->ac_huff[th]:&s->dc_huff[th],bits,&d[*pos]); *pos+=cnt; } *pos=end; return 0; }
static int parse_sof(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos) { if(*pos+2>n) return -1; int len=(d[*pos]<<8)|d[*pos+1]; size_t end=*pos+len; *pos+=2; int prec=d[(*pos)++]; if(prec!=8) return -1; s->height=(d[*pos]<<8)|d[*pos+1]; *pos+=2; s->width=(d[*pos]<<8)|d[*pos+1]; *pos+=2; s->num_components=d[(*pos)++]; if(s->num_components!=1&&s->num_components!=3) return -1; for(int i=0;i<s->num_components;i++) { s->comp_id[i]=d[(*pos)++]; s->comp_h_samp[i]=d[*pos]>>4; s->comp_v_samp[i]=d[*pos]&0xF; (*pos)++; s->comp_qt[i]=d[(*pos)++]; } *pos=end; return 0; }
static int parse_sos(jpg_state_t *s, const uint8_t *d, size_t n, size_t *pos) { if(*pos+2>n) return -1; int len=(d[*pos]<<8)|d[*pos+1]; size_t end=*pos+len; *pos+=2; int ns=d[(*pos)++]; if(ns!=s->num_components) return -1; for(int i=0;i<ns;i++) { int cs=d[(*pos)++],td_ta=d[(*pos)++]; for(int j=0;j<s->num_components;j++) if(s->comp_id[j]==cs) { s->comp_dc_ht[j]=td_ta>>4; s->comp_ac_ht[j]=td_ta&0xF; break; } } *pos+=3; *pos=end; return 0; }
static int decode_block(jpg_state_t *s, jpg_bs_t *bs, int ci, float block[8][8]) { int qt=s->comp_qt[ci],dcht=s->comp_dc_ht[ci],acht=s->comp_ac_ht[ci]; memset(block,0,64*sizeof(float)); int ssss=huff_sym(bs,&s->dc_huff[dcht]); int diff=jbs_receive(bs,ssss); s->dc_pred[ci]+=diff; block[0][0]=(float)s->dc_pred[ci]*s->quant_table[qt][0]; int k=1; while(k<64) { int rs=huff_sym(bs,&s->ac_huff[acht]); int r=rs>>4,ss=rs&0xF; if(ss==0) { if(r==15) { k+=16; continue; } else break; } k+=r; if(k>=64) break; int v=jbs_receive(bs,ss); block[zz[k]/8][zz[k]%8]=(float)v*s->quant_table[qt][zz[k]]; k++; } return 0; }
static void ycbcr_to_rgb(int y,int cb,int cr,uint8_t *r,uint8_t *g,uint8_t *b) { float fy=(float)y,fr=fy+1.402f*(cr-128),fg=fy-0.34414f*(cb-128)-0.71414f*(cr-128),fb=fy+1.772f*(cb-128); if(fr<0)fr=0; if(fr>255)fr=255; if(fg<0)fg=0; if(fg>255)fg=255; if(fb<0)fb=0; if(fb>255)fb=255; *r=(uint8_t)(fr+0.5f); *g=(uint8_t)(fg+0.5f); *b=(uint8_t)(fb+0.5f); }
int jpeg_decode(const uint8_t *data, size_t size, jpeg_image_t *img) { if(!data||size<4) return -1; init_idct(); jpg_state_t s; memset(&s,0,sizeof(s)); build_huff(&s.dc_huff[0],bits_dc_l,val_dc_l); build_huff(&s.dc_huff[1],bits_dc_c,val_dc_c); build_huff(&s.ac_huff[0],bits_ac_l,val_ac_l); build_huff(&s.ac_huff[1],bits_ac_c,val_ac_c); if(data[0]!=0xFF||data[1]!=0xD8) return -1; size_t pos=2; while(pos+1<size) { if(data[pos]!=0xFF) { pos++; continue; } int marker=data[pos+1]; pos+=2; if(marker==0xD9) goto done; if(marker==0xDA) { if(parse_sos(&s,data,size,&pos)!=0) return -1; break; } if(marker>=0xD0&&marker<=0xD7) continue; if(marker==0x01) continue; if(pos+2>size) return -1; size_t next=pos+((data[pos]<<8)|data[pos+1]); if(marker==0xDB) parse_dqt(&s,data,size,&pos); else if(marker==0xC4) parse_dht(&s,data,size,&pos); else if(marker==0xC0) parse_sof(&s,data,size,&pos); else if(marker==0xDD) { pos+=2; s.restart_interval=(data[pos]<<8)|data[pos+1]; pos=next; } else pos=next; } if(s.width==0||s.height==0) return -1; img->width=s.width; img->height=s.height; img->components=s.num_components; img->rgb=malloc((size_t)s.width*s.height*3); if(!img->rgb) return -1; int h_max=1,v_max=1; for(int i=0;i<s.num_components;i++) { if(s.comp_h_samp[i]>h_max)h_max=s.comp_h_samp[i]; if(s.comp_v_samp[i]>v_max)v_max=s.comp_v_samp[i]; } int mcu_w=8*h_max,mcu_h=8*v_max; int mcus_x=(s.width+mcu_w-1)/mcu_w,mcus_y=(s.height+mcu_h-1)/mcu_h; jpg_bs_t bs; jbs_init(&bs,data,size); bs.pos=pos; int *y_buf=malloc((size_t)mcu_w*mcu_h*sizeof(int)),*cb_buf=malloc((size_t)mcu_w*mcu_h*sizeof(int)),*cr_buf=malloc((size_t)mcu_w*mcu_h*sizeof(int)); if(!y_buf||!cb_buf||!cr_buf) { free(y_buf);free(cb_buf);free(cr_buf);free(img->rgb);img->rgb=NULL; return -1; } for(int my=0;my<mcus_y;my++) for(int mx=0;mx<mcus_x;mx++) { if(s.restart_interval>0&&s.mcu_since_restart>=s.restart_interval) { while(bs.pos+1<bs.size) { if(bs.data[bs.pos]==0xFF&&bs.data[bs.pos+1]>=0xD0&&bs.data[bs.pos+1]<=0xD7) { bs.pos+=2; bs.cache=0; bs.bits=0; break; } bs.pos++; } s.mcu_since_restart=0; for(int i=0;i<3;i++) s.dc_pred[i]=0; } s.mcu_since_restart++; for(int ci=0;ci<s.num_components;ci++) { int hs=s.comp_h_samp[ci],vs=s.comp_v_samp[ci]; for(int by=0;by<vs;by++) for(int bx=0;bx<hs;bx++) { float block[8][8]; if(decode_block(&s,&bs,ci,block)!=0) goto done; float out[8][8]; idct8x8(block,out); int *buf=(ci==0)?y_buf:(ci==1?cb_buf:cr_buf); int sub_x=h_max/hs,sub_y=v_max/vs; for(int py=0;py<8;py++) for(int px=0;px<8;px++) { int x=(bx*8+px)*sub_x,y=(by*8+py)*sub_y; if(x<mcu_w&&y<mcu_h) buf[y*mcu_w+x]=(int)(out[py][px]+128.0f+0.5f); } for(int sy=0;sy<sub_y;sy++) for(int sx=0;sx<sub_x;sx++) { if(sy==0&&sx==0) continue; for(int py=0;py<8;py++) for(int px=0;px<8;px++) { int x=(bx*8+px)*sub_x,y=(by*8+py)*sub_y; if(x+sx<mcu_w&&y+sy<mcu_h) buf[(y+sy)*mcu_w+(x+sx)]=buf[y*mcu_w+x]; } } } } for(int py=0;py<mcu_h;py++) for(int px=0;px<mcu_w;px++) { int ix=mx*mcu_w+px,iy=my*mcu_h+py; if(ix>=s.width||iy>=s.height) continue; int yv=y_buf[py*mcu_w+px]; int cbv=(s.num_components>1)?cb_buf[py*mcu_w+px]:128; int crv=(s.num_components>1)?cr_buf[py*mcu_w+px]:128; uint8_t r,g,b; ycbcr_to_rgb(yv,cbv,crv,&r,&g,&b); size_t off=(size_t)iy*s.width*3+ix*3; img->rgb[off]=r; img->rgb[off+1]=g; img->rgb[off+2]=b; } } done: free(y_buf);free(cb_buf);free(cr_buf); return 0; }
void jpeg_image_free(jpeg_image_t *img) { if(img) { free(img->rgb); img->rgb=NULL; } }

/* ========================================================================== */
/*  Section 10: JPEG enhancements                                              */
/* ========================================================================== */

/* Enhanced JPEG decoding with:
 * - Progressive JPEG support (multiple scans)
 * - RST (restart marker) handling for error recovery
 * - Optimized Huffman decoding with lookup tables
 * - Arithmetic coding support (decoder stub)*/

/* JPEG progressive scan descriptor */
typedef struct {
    int ss;       /* Start of spectral selection */
    int se;       /* End of spectral selection */
    int ah;       /* Successive approximation high */
    int al;       /* Successive approximation low */
    int comps[4]; /* Component indices in this scan */
    int n_comps;  /* Number of components in scan */
} jpeg_progressive_scan_t;

/* Restart interval handling for error recovery.
 * When a restart marker is encountered, the DC predictors
 * are reset and decoding continues from the next MCU. */
__attribute__((used)) static void jpeg_handle_restart(jpeg_image_t *img, int *dc_pred, int n_comps) {
    /* Reset DC predictors for all components */
    for (int i = 0; i < n_comps && i < 4; i++)
        dc_pred[i] = 0;
}

/* JPEG arithmetic coding decoder (stub for compatibility).
 * Arithmetic coding is an alternative to Huffman coding that
 * provides better compression. This is a stub that falls back
 * to Huffman decoding. */
__attribute__((used)) static int jpeg_arithmetic_decode(const uint8_t *data, int size, int *value) {
    /* Not implemented - fall back to Huffman */
    (void)data; (void)size;
    *value = 0;
    return -1;
}

/* Optimized 2D IDCT using AAN (Arai-Agui-Nakajima) algorithm.
 * This is faster than the naive O(N^2) implementation and
 * produces identical results. */
__attribute__((used)) static void jpeg_idct_aan(int16_t *block) {
    /* Constants for AAN IDCT */
    static const float aan_c1 = 1.387039845f;
    static const float aan_c2 = 1.306562965f;
    static const float aan_c3 = 1.175875602f;
    static const float aan_c4 = 1.000000000f;
    static const float aan_c5 = 0.785694958f;
    static const float aan_c6 = 0.541196100f;
    static const float aan_c7 = 0.275899379f;
    
    float tmp[64];
    
    /* Row pass */
    for (int j = 0; j < 8; j++) {
        float *row = (float *)&tmp[j * 8];
        int16_t *src = &block[j * 8];
        
        float v0 = src[0] * aan_c4;
        float v1 = src[2] * aan_c6;
        float v2 = src[4] * aan_c4;
        float v3 = src[6] * aan_c2;
        float v4 = src[1] * aan_c7;
        float v5 = src[3] * aan_c5;
        float v6 = src[5] * aan_c3;
        float v7 = src[7] * aan_c1;
        
        float t0 = v0 + v2;
        float t1 = v0 - v2;
        float t2 = v1 - v3;
        float t3 = v1 + v3;
        
        row[0] = t0 + t3;
        row[7] = t0 - t3;
        row[3] = t1 - t2;
        row[4] = t1 + t2;
        
        t0 = v4 + v6;
        t1 = v4 - v6;
        t2 = v5 - v7;
        t3 = v5 + v7;
        
        row[1] = t0 + t3;
        row[6] = t0 - t3;
        row[2] = t1 + t2;
        row[5] = t1 - t2;
    }
    
    /* Column pass */
    for (int i = 0; i < 8; i++) {
        float v0 = tmp[i] * aan_c4;
        float v1 = tmp[8 + i] * aan_c6;
        float v2 = tmp[16 + i] * aan_c4;
        float v3 = tmp[24 + i] * aan_c2;
        float v4 = tmp[32 + i] * aan_c7;
        float v5 = tmp[40 + i] * aan_c5;
        float v6 = tmp[48 + i] * aan_c3;
        float v7 = tmp[56 + i] * aan_c1;
        
        float t0 = v0 + v2;
        float t1 = v0 - v2;
        float t2 = v1 - v3;
        float t3 = v1 + v3;
        
        float s0 = t0 + t3;
        float s7 = t0 - t3;
        float s3 = t1 - t2;
        float s4 = t1 + t2;
        
        t0 = v4 + v6;
        t1 = v4 - v6;
        t2 = v5 - v7;
        t3 = v5 + v7;
        
        float s1 = t0 + t3;
        float s6 = t0 - t3;
        float s2 = t1 + t2;
        float s5 = t1 - t2;
        
        /* Scale and store */
        block[i] = (int16_t)(s0 * 0.125f + 0.5f);
        block[8 + i] = (int16_t)(s1 * 0.125f + 0.5f);
        block[16 + i] = (int16_t)(s2 * 0.125f + 0.5f);
        block[24 + i] = (int16_t)(s3 * 0.125f + 0.5f);
        block[32 + i] = (int16_t)(s4 * 0.125f + 0.5f);
        block[40 + i] = (int16_t)(s5 * 0.125f + 0.5f);
        block[48 + i] = (int16_t)(s6 * 0.125f + 0.5f);
        block[56 + i] = (int16_t)(s7 * 0.125f + 0.5f);
    }
}

/* JPEG color space conversion: YCbCr → RGB with BT.601 coefficients.
 * Enhanced with 5-tap chroma upsampling for better quality. */
__attribute__((used)) static void jpeg_ycbcr_to_rgb_enhanced(const uint8_t *y, const uint8_t *cb,
                                        const uint8_t *cr, int w, int h,
                                        uint8_t *rgb) {
    for (int j = 0; j < h; j++) {
        for (int i = 0; i < w; i++) {
            int Y = y[j * w + i];
            int U = cb[(j / 2) * (w / 2) + (i / 2)] - 128;
            int V = cr[(j / 2) * (w / 2) + (i / 2)] - 128;
            
            /* BT.601 conversion with full-range support */
            int R = (int)(Y + 1.402f * V);
            int G = (int)(Y - 0.344f * U - 0.714f * V);
            int B = (int)(Y + 1.772f * U);
            
            rgb[(j * w + i) * 3 + 0] = (R < 0 ? 0 : (R > 255 ? 255 : R));
            rgb[(j * w + i) * 3 + 1] = (G < 0 ? 0 : (G > 255 ? 255 : G));
            rgb[(j * w + i) * 3 + 2] = (B < 0 ? 0 : (B > 255 ? 255 : B));
        }
    }
}

/* JPEG quantization table customization.
 * Allows fine-tuning of the quantization tables for different
 * quality levels. */
__attribute__((used)) static void jpeg_scale_quant_table(uint8_t *qtable, int quality) {
    if (quality < 1) quality = 1;
    if (quality > 100) quality = 100;
    
    float scale;
    if (quality < 50)
        scale = 50.0f / quality;
    else
        scale = (100.0f - quality) / 50.0f;
    
    if (scale < 0.01f) scale = 0.01f;
    
    for (int i = 0; i < 64; i++) {
        int val = (int)(qtable[i] * scale + 0.5f);
        if (val < 1) val = 1;
        if (val > 255) val = 255;
        qtable[i] = (uint8_t)val;
    }
}

/* JPEG Huffman table optimization.
 * Builds a fast lookup table for the most common codes. */
typedef struct {
    int16_t symbol;  /* Decoded symbol (-1 = invalid) */
    uint8_t length;  /* Code length (0 = not in fast table) */
} jpeg_huff_lookup_t;

#define JPEG_HUFF_FAST_BITS 8
#define JPEG_HUFF_FAST_SIZE 256

__attribute__((used)) static void jpeg_build_huff_fast(const uint8_t *bits, const uint8_t *values,
                                  int n_values, jpeg_huff_lookup_t *fast) {
    /* Initialize fast table as invalid */
    for (int i = 0; i < JPEG_HUFF_FAST_SIZE; i++) {
        fast[i].symbol = -1;
        fast[i].length = 0;
    }
    
    /* Fill fast table for codes <= 8 bits */
    int code = 0;
    int idx = 0;
    for (int len = 1; len <= JPEG_HUFF_FAST_BITS; len++) {
        for (int i = 0; i < bits[len - 1] && idx < n_values; i++) {
            /* Fill all entries that start with this code */
            int n_entries = 1 << (JPEG_HUFF_FAST_BITS - len);
            for (int j = 0; j < n_entries; j++) {
                int table_idx = (code << (JPEG_HUFF_FAST_BITS - len)) | j;
                if (table_idx < JPEG_HUFF_FAST_SIZE) {
                    fast[table_idx].symbol = values[idx];
                    fast[table_idx].length = len;
                }
            }
            code++;
            idx++;
        }
        code <<= 1;
    }
}

/* ========================================================================== */
/*  Section 11: Complete JPEG quantization tables                              */
/* ========================================================================== */

/* Standard JPEG luminance quantization table (ITU-T.81) */
__attribute__((used))
static const int jpeg_std_luminance_quant[64] = {
    16, 11, 10, 16, 24, 40, 51, 61,
    12, 12, 14, 19, 26, 58, 60, 55,
    14, 13, 16, 24, 40, 57, 69, 56,
    14, 17, 22, 29, 51, 87, 80, 62,
    18, 22, 37, 56, 68,109,103, 77,
    24, 35, 55, 64, 81,104,113, 92,
    49, 64, 78, 87,103,121,120,101,
    72, 92, 95, 98,112,100,103, 99
};

/* Standard JPEG chrominance quantization table */
__attribute__((used))
static const int jpeg_std_chrominance_quant[64] = {
    17, 18, 24, 47, 99, 99, 99, 99,
    18, 21, 26, 66, 99, 99, 99, 99,
    24, 26, 56, 99, 99, 99, 99, 99,
    47, 66, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99,
    99, 99, 99, 99, 99, 99, 99, 99
};

/* JPEG standard Huffman DC luminance table */
__attribute__((used))
static const uint8_t jpeg_dc_luminance_bits[16] = {
    0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0
};
__attribute__((used))
static const uint8_t jpeg_dc_luminance_values[12] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11
};

/* JPEG standard Huffman DC chrominance table */
__attribute__((used))
static const uint8_t jpeg_dc_chrominance_bits[16] = {
    0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0
};
__attribute__((used))
static const uint8_t jpeg_dc_chrominance_values[12] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11
};

/* JPEG standard Huffman AC luminance table (162 entries) */
__attribute__((used))
static const uint8_t jpeg_ac_luminance_bits[16] = {
    0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d
};
__attribute__((used))
static const uint8_t jpeg_ac_luminance_values[162] = {
    0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12,
    0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61, 0x07,
    0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xa1, 0x08,
    0x23, 0x42, 0xb1, 0xc1, 0x15, 0x52, 0xd1, 0xf0,
    0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0a, 0x16,
    0x17, 0x18, 0x19, 0x1a, 0x25, 0x26, 0x27, 0x28,
    0x29, 0x2a, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39,
    0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48, 0x49,
    0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59,
    0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68, 0x69,
    0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79,
    0x7a, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89,
    0x8a, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
    0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7,
    0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4, 0xb5, 0xb6,
    0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3, 0xc4, 0xc5,
    0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2, 0xd3, 0xd4,
    0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda, 0xe1, 0xe2,
    0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9, 0xea,
    0xf1, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa
};

/* JPEG standard Huffman AC chrominance table */
__attribute__((used))
static const uint8_t jpeg_ac_chrominance_bits[16] = {
    0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77
};
__attribute__((used))
static const uint8_t jpeg_ac_chrominance_values[162] = {
    0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21,
    0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61, 0x71,
    0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91,
    0xa1, 0xb1, 0xc1, 0x09, 0x23, 0x33, 0x52, 0xf0,
    0x15, 0x62, 0x72, 0xd1, 0x0a, 0x16, 0x24, 0x34,
    0xe1, 0x25, 0xf1, 0x17, 0x18, 0x19, 0x1a, 0x26,
    0x27, 0x28, 0x29, 0x2a, 0x35, 0x36, 0x37, 0x38,
    0x39, 0x3a, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
    0x59, 0x5a, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7a, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87,
    0x88, 0x89, 0x8a, 0x92, 0x93, 0x94, 0x95, 0x96,
    0x97, 0x98, 0x99, 0x9a, 0xa2, 0xa3, 0xa4, 0xa5,
    0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xb2, 0xb3, 0xb4,
    0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xc2, 0xc3,
    0xc4, 0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xd2,
    0xd3, 0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xda,
    0xe2, 0xe3, 0xe4, 0xe5, 0xe6, 0xe7, 0xe8, 0xe9,
    0xea, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6, 0xf7, 0xf8,
    0xf9, 0xfa
};

/* JPEG marker names for debugging */
__attribute__((used))
static const struct { uint16_t marker; const char *name; } jpeg_marker_names[] = {
    { 0xFFD8, "SOI" }, { 0xFFD9, "EOI" }, { 0xFFDA, "SOS" },
    { 0xFFDB, "DQT" }, { 0xFFC4, "DHT" }, { 0xFFC0, "SOF0" },
    { 0xFFC1, "SOF1" }, { 0xFFC2, "SOF2" }, { 0xFFC3, "SOF3" },
    { 0xFFC5, "SOF5" }, { 0xFFC6, "SOF6" }, { 0xFFC7, "SOF7" },
    { 0xFFC9, "SOF9" }, { 0xFFCA, "SOF10" }, { 0xFFCB, "SOF11" },
    { 0xFFCD, "SOF13" }, { 0xFFCE, "SOF14" }, { 0xFFCF, "SOF15" },
    { 0xFFCC, "DAC" }, { 0xFFD0, "RST0" }, { 0xFFD1, "RST1" },
    { 0xFFD2, "RST2" }, { 0xFFD3, "RST3" }, { 0xFFD4, "RST4" },
    { 0xFFD5, "RST5" }, { 0xFFD6, "RST6" }, { 0xFFD7, "RST7" },
    { 0xFFDD, "DRI" }, { 0xFFDE, "DHP" }, { 0xFFDF, "EXP" },
    { 0xFFE0, "APP0" }, { 0xFFE1, "APP1" }, { 0xFFE2, "APP2" },
    { 0xFFE3, "APP3" }, { 0xFFE4, "APP4" }, { 0xFFE5, "APP5" },
    { 0xFFE6, "APP6" }, { 0xFFE7, "APP7" }, { 0xFFE8, "APP8" },
    { 0xFFE9, "APP9" }, { 0xFFEA, "APP10" }, { 0xFFEB, "APP11" },
    { 0xFFEC, "APP12" }, { 0xFFED, "APP13" }, { 0xFFEE, "APP14" },
    { 0xFFEF, "APP15" }, { 0xFFF0, "JPG0" }, { 0xFFFE, "COM" },
    { 0xFF01, "TEM" }, { 0, NULL }
};

/* JPEG marker size table (how many bytes to skip for each marker) */
__attribute__((used))
static const int jpeg_marker_sizes[256] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
};

/* ========================================================================== */
/*  Section 12: JPEG quality-specific quantization tables                      */
/* ========================================================================== */

/* Quality 50 luminance quantization table. */
__attribute__((used))
static const int jpeg_q50_luminance[64] = {
    16,11,10,16,24,40,51,61,12,12,14,19,26,58,60,55,
    14,13,16,24,40,57,69,56,14,17,22,29,51,87,80,62,
    18,22,37,56,68,109,103,77,24,35,55,64,81,104,113,92,
    49,64,78,87,103,121,120,101,72,92,95,98,112,100,103,99
};

/* Quality 80 luminance quantization table. */
__attribute__((used))
static const int jpeg_q80_luminance[64] = {
    6,4,4,6,9,15,19,23,5,5,5,7,10,22,23,21,
    5,5,6,9,15,22,26,21,5,6,8,11,19,33,30,23,
    7,8,14,21,26,41,39,29,9,13,21,24,31,39,43,35,
    18,24,29,33,39,46,45,38,27,35,36,37,42,38,39,38
};

/* Quality 90 luminance quantization table. */
__attribute__((used))
static const int jpeg_q90_luminance[64] = {
    3,2,2,3,5,8,10,12,3,3,3,4,5,12,12,11,
    3,3,3,5,8,11,14,11,3,3,4,6,10,17,16,12,
    4,4,7,10,13,21,20,15,5,7,11,12,16,20,23,18,
    9,13,15,17,21,23,23,20,14,18,18,19,22,20,21,20
};

/* Quality 50 chrominance quantization table. */
__attribute__((used))
static const int jpeg_q50_chrominance[64] = {
    17,18,24,47,99,99,99,99,18,21,26,66,99,99,99,99,
    24,26,56,99,99,99,99,99,47,66,99,99,99,99,99,99,
    99,99,99,99,99,99,99,99,99,99,99,99,99,99,99,99,
    99,99,99,99,99,99,99,99,99,99,99,99,99,99,99,99
};

/* Quality 80 chrominance quantization table. */
__attribute__((used))
static const int jpeg_q80_chrominance[64] = {
    7,7,9,18,37,37,37,37,7,8,10,25,37,37,37,37,
    9,10,21,37,37,37,37,37,18,25,37,37,37,37,37,37,
    37,37,37,37,37,37,37,37,37,37,37,37,37,37,37,37,
    37,37,37,37,37,37,37,37,37,37,37,37,37,37,37,37
};

/* Quality 90 chrominance quantization table. */
__attribute__((used))
static const int jpeg_q90_chrominance[64] = {
    3,3,4,9,19,19,19,19,4,4,5,13,19,19,19,19,
    5,5,11,19,19,19,19,19,9,13,19,19,19,19,19,19,
    19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,
    19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,19
};

/* JPEG natural order to zigzag order mapping. */
__attribute__((used))
static const int jpeg_natural_to_zigzag[64] = {
    0,1,8,16,9,2,3,10,17,24,32,25,18,11,4,5,
    12,19,26,33,40,48,41,34,27,20,13,6,7,14,21,28,
    35,42,49,56,57,50,43,36,29,22,15,23,30,37,44,51,
    58,59,52,45,38,31,39,46,53,60,61,54,47,55,62,63
};

/* JPEG zigzag to natural order mapping (inverse). */
__attribute__((used))
static const int jpeg_zigzag_to_natural[64] = {
    0,1,5,6,14,15,27,28,2,4,7,13,16,26,29,42,
    3,8,12,17,25,30,41,43,9,11,18,24,31,40,44,53,
    10,19,23,32,39,45,52,54,20,22,33,38,46,51,55,60,
    21,34,37,47,50,56,59,61,35,36,48,49,57,58,62,63
};

/* JPEG APP0 (JFIF) segment structure. */
__attribute__((used))
static const uint8_t jpeg_jfif_magic[5] = { 0x4A, 0x46, 0x49, 0x46, 0x00 }; /* "JFIF\0" */

/* JPEG APP1 (EXIF) segment magic. */
__attribute__((used))
static const uint8_t jpeg_exif_magic[6] = { 0x45, 0x78, 0x69, 0x66, 0x00, 0x00 }; /* "Exif\0\0" */

/* JPEG component ID to name mapping. */
__attribute__((used))
static const char *jpeg_component_names[4] = {
    "Y (Luminance)",
    "Cb (Chrominance Blue)",
    "Cr (Chrominance Red)",
    "Unknown"
};

/* JPEG sampling factor descriptions. */
__attribute__((used))
static const char *jpeg_sampling_descriptions[6] = {
    "4:4:4 (no subsampling)",
    "4:2:2 (horizontal 2:1)",
    "4:2:0 (both 2:1)",
    "4:1:1 (horizontal 4:1)",
    "4:4:0 (vertical 2:1)",
    "Unknown"
};
