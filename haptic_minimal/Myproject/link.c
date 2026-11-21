#include "link.h"
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
uint16_t link_crc(const uint8_t *data,size_t length) {
    uint16_t crc=0xffff;
    for (size_t i=0;i<length;i++) {
        crc^=(uint16_t)((uint16_t)data[i]<<8);
        for (unsigned b=0;b<8;b++) crc=(uint16_t)((crc&0x8000)?(crc<<1)^0x1021:crc<<1);
    }
    return crc;
}
static void emit(Controller *c,const char *payload,LinkSend send) {
    char frame[384]; size_t n=strlen(payload);
    if (n>sizeof(frame)-8) { ct_trip(c,ERR_TX); return; }
    snprintf(frame,sizeof(frame),"%s*%04X\r\n",payload,(unsigned)link_crc((const uint8_t *)payload,n));
    if (!send || !send(frame)) ct_trip(c,ERR_TX);
}
static void response(RobotLink *l,Controller *c,const char *kind,uint32_t seq,
                     const char *cmd,const char *status,LinkSend send) {
    char payload[128];
    snprintf(payload,sizeof(payload),"%s,%lu,%lu,%s,%s",kind,(unsigned long)l->session,
             (unsigned long)seq,cmd,status);
    emit(c,payload,send);
}
void link_init(RobotLink *l,uint32_t seed) { memset(l,0,sizeof(*l)); l->session=seed; }
static bool integer(const char *s,uint32_t *v) {
    if (!*s) return false;
    uint32_t n=0;
    for (;*s;s++) {
        if (*s<'0'||*s>'9') return false;
        uint32_t digit=(uint32_t)(*s-'0');
        if (n>(UINT32_MAX-digit)/10) return false;
        n=n*10+digit;
    }
    *v=n; return true;
}
static bool number(const char *s,float *v) {
    /* Decimal only: no whitespace, NaN, Inf, hex or exponent encodings. */
    if (!*s) return false;
    unsigned dots=0,digits=0;
    for (const char *p=s;*p;p++) {
        if (*p=='.') { if (++dots>1) return false; }
        else if (*p>='0'&&*p<='9') digits++;
        else return false;
    }
    if (!digits) return false;
    *v=strtof(s,NULL); return isfinite(*v);
}
static void parse(RobotLink *l,Controller *c,uint32_t now,LinkSend send) {
    char *star=strchr(l->rx,'*');
    if (!star || strlen(star+1)!=4) return;
    for (unsigned i=1;i<=4;i++) if (!isxdigit((unsigned char)star[i])) return;
    unsigned long supplied=strtoul(star+1,NULL,16);
    if (supplied!=link_crc((const uint8_t *)l->rx,(size_t)(star-l->rx))) return;
    *star=0;
    char *fields[5]; unsigned count=1; fields[0]=l->rx;
    for (char *p=l->rx;*p;p++) if (*p==',') {
        if (count>=5) return;
        *p=0; fields[count++]=p+1;
    }
    uint32_t sid,seq; float value;
    if (count!=5 || strcmp(fields[0],"CMD") || !integer(fields[1],&sid) ||
        !integer(fields[2],&seq) || !number(fields[4],&value)) return;
    const char *cmd=fields[3];
    if (!strcmp(cmd,"HELLO") && sid==0 && seq==0 && value==0) {
        ct_stop(c); l->connected=true; l->last_seq=0; l->telemetry_seq=0;
        if (++l->session==0) ++l->session;
        l->pending=true; l->pending_seq=0; strcpy(l->pending_cmd,"HELLO");
        response(l,c,"ACK",0,"HELLO","ACCEPTED",send); return;
    }
    if (!l->connected || sid!=l->session || !seq || seq<=l->last_seq) {
        response(l,c,"RESULT",seq,"FRAME","SESSION_OR_SEQUENCE",send); return;
    }
    /* Consume sequence even for rejected semantic commands; never re-execute a frame. */
    l->last_seq=seq;
    bool stop=!strcmp(cmd,"STOP") && value==0;
    if (l->pending && !stop) { response(l,c,"RESULT",seq,"FRAME","BUSY",send); return; }
    if (stop && l->pending) {
        response(l,c,"RESULT",l->pending_seq,l->pending_cmd,"SUPERSEDED_BY_STOP",send);
        l->pending=false;
    }
    bool accepted=false;
    if (stop) { ct_stop(c); accepted=true; }
    else if (!strcmp(cmd,"START") && value==0) accepted=ct_start(c,now);
    else if (!strcmp(cmd,"SET_TARGET")) accepted=ct_set_target(c,now,value);
    else if (!strcmp(cmd,"CLEAR_FAULT") && value==0) accepted=ct_clear(c,now);
    if (!accepted) { response(l,c,"RESULT",seq,"FRAME","REJECTED",send); return; }
    l->pending=true; l->pending_seq=seq;
    snprintf(l->pending_cmd,sizeof(l->pending_cmd),"%s",cmd);
    response(l,c,"ACK",seq,cmd,"ACCEPTED",send);
}
void link_byte(RobotLink *l,Controller *c,uint32_t now,uint8_t byte,LinkSend send) {
    if ((c->faults&ERR_LINK) && !l->link_fault_seen) {
        l->connected=false; l->link_fault_seen=true;
    } else if (!(c->faults&ERR_LINK)) l->link_fault_seen=false;
    if (byte=='\n') {
        if (!l->dropping) {
            if (l->used && l->rx[l->used-1]=='\r') --l->used;
            l->rx[l->used]=0; parse(l,c,now,send);
        }
        l->used=0; l->dropping=false;
    } else if (!l->dropping) {
        if (byte<32 && byte!='\r') { l->dropping=true; l->used=0; }
        else if (byte>126 || l->used>=sizeof(l->rx)-1) {
            l->dropping=true; l->used=0; ct_trip(c,ERR_RX);
        } else l->rx[l->used++]=(char)byte;
    }
}
void link_after_step(RobotLink *l,Controller *c,LinkSend send) {
    if (!l->pending) return;
    bool zero_required=!strcmp(l->pending_cmd,"STOP") || !strcmp(l->pending_cmd,"HELLO") ||
                       !strcmp(l->pending_cmd,"CLEAR_FAULT");
    bool ok=c->output_ok && (!zero_required || c->duty==0);
    if (!zero_required && c->state==CT_FAULT) ok=false;
    response(l,c,"RESULT",l->pending_seq,l->pending_cmd,ok?"OUTPUT_COMMITTED":"FAILED",send);
    if (!strcmp(l->pending_cmd,"STOP")) l->connected=false;
    l->pending=false;
}
void link_overflow(RobotLink *l,Controller *c) {
    l->used=0; l->dropping=true; l->pending=false; l->connected=false;
    ct_trip(c,ERR_RX);
}
void link_telemetry(RobotLink *l,Controller *c,uint32_t now,LinkSend send) {
    char payload[320];
    int length=snprintf(payload,sizeof(payload),
        "DATA,%lu,%lu,%lu,%u,%u,%lu,%u,%lu,%.3f,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%u",
        (unsigned long)l->session,(unsigned long)l->telemetry_seq++,(unsigned long)now,(unsigned)c->state,(unsigned)c->mode,
        (unsigned long)c->faults,(unsigned)ct_fresh(c,now),(unsigned long)(now-c->sample_ms),
        (double)c->angle_deg,(double)c->speed_dps,(double)c->torque_nm,
        (double)c->requested_nm,(double)c->effective_nm,(double)c->current_a,
        (double)(10*c->duty),(double)c->duty,(unsigned)c->output_ok);
    if (length<0 || (size_t)length>=sizeof(payload)) { ct_trip(c,ERR_TX); return; }
    emit(c,payload,send);
}
