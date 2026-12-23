#pragma once
#include <Arduino.h>
#include <map>
#include <algorithm>
constexpr size_t CONTENT_LENGTH_UNKNOWN=static_cast<size_t>(-1);
class WebServer {
 public:
  std::map<std::string,String> fields, headers;
  int status=0;
  String body;
  size_t contentLength=0, chunks=0, maxChunk=0;
  bool hasArg(const char *k) { return fields.count(k); }
  String arg(const char *k) { return fields[k]; }
  void send(int code,const char *,const String &value) { status=code; body=value;maxChunk=std::max(maxChunk,value.length()); }
  void setContentLength(size_t n){contentLength=n;}
  void sendContent(const String &value){body+=value;++chunks;maxChunk=std::max(maxChunk,value.length());}
  void sendHeader(const char *key,const char *value,bool = false) { headers[key]=value; }
};
