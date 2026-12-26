// Synthetic byte streams only. Exercise every split and resynchronization.
#include "../transport.hpp"

int main() {
    im6014::RawReply good{},out{};
    good[0]=0xfc;good[1]=0xee;good[2]=0x12;
    im6014::put32(good.data()+22,im6014::crc(good.data()+2,5));
    for(std::size_t split=1;split<good.size();++split) {
        r4::LiveReplyBuffer buffer;
        if(buffer.accept(good.data(),split,out))return 1;
        if(!buffer.accept(good.data()+split,good.size()-split,out)||out!=good)return 2;
        if(buffer.bytesRead()!=26||buffer.crcErrors()!=0)return 3;
    }
    auto bad=good;
    bad.back()^=1;
    r4::LiveReplyBuffer buffer;
    if(buffer.accept(bad.data(),bad.size(),out)||buffer.crcErrors()!=1)return 4;
    std::array<uint8_t,256> noise{};
    std::copy(good.begin(),good.end(),noise.end()-26);
    if(!buffer.accept(noise.data(),noise.size(),out)||out!=good)return 5;
    if(buffer.bytesRead()!=282||buffer.crcErrors()!=1)return 6;
    r4::LiveReplyBuffer fresh;
    if(fresh.accept(good.data()+1,25,out))return 7;
    if(!fresh.accept(good.data(),26,out)||im6014::decode(out).id!=2)return 8;
    return 0;
}
