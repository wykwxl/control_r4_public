#pragma once
#include <GLFW/glfw3.h>
#include <array>
#include <algorithm>
#include <cctype>
#include <cstddef>
#include <string>
#include <stdexcept>
#include <vector>

// Compact ASCII HUD, batched into one triangle draw. Display only: no mjData access.
// Rows are explicit 5x7 pixel patterns; lowercase uses the matching uppercase glyph.
class FastHud {
 struct Vertex {float x,y,r,g,b,a;};
 std::vector<Vertex> vertices;
 template<class F> static F proc(const char* name){auto p=glfwGetProcAddress(name);if(!p)throw std::runtime_error(std::string("Missing HUD GL entry: ")+name);return reinterpret_cast<F>(p);}
 static std::array<unsigned char,7> glyph(char ch){
  switch(std::toupper(static_cast<unsigned char>(ch))){
   case 'A':return {14,17,17,31,17,17,17};case 'B':return {30,17,17,30,17,17,30};
   case 'C':return {14,17,16,16,16,17,14};case 'D':return {30,17,17,17,17,17,30};
   case 'E':return {31,16,16,30,16,16,31};case 'F':return {31,16,16,30,16,16,16};
   case 'G':return {14,17,16,23,17,17,15};case 'H':return {17,17,17,31,17,17,17};
   case 'I':return {14,4,4,4,4,4,14};case 'J':return {7,2,2,2,2,18,12};
   case 'K':return {17,18,20,24,20,18,17};case 'L':return {16,16,16,16,16,16,31};
   case 'M':return {17,27,21,21,17,17,17};case 'N':return {17,25,21,19,17,17,17};
   case 'O':return {14,17,17,17,17,17,14};case 'P':return {30,17,17,30,16,16,16};
   case 'Q':return {14,17,17,17,21,18,13};case 'R':return {30,17,17,30,20,18,17};
   case 'S':return {15,16,16,14,1,1,30};case 'T':return {31,4,4,4,4,4,4};
   case 'U':return {17,17,17,17,17,17,14};case 'V':return {17,17,17,17,17,10,4};
   case 'W':return {17,17,17,21,21,21,10};case 'X':return {17,17,10,4,10,17,17};
   case 'Y':return {17,17,10,4,4,4,4};case 'Z':return {31,1,2,4,8,16,31};
   case '0':return {14,17,19,21,25,17,14};case '1':return {4,12,4,4,4,4,14};
   case '2':return {14,17,1,2,4,8,31};case '3':return {30,1,1,14,1,1,30};
   case '4':return {2,6,10,18,31,2,2};case '5':return {31,16,16,30,1,1,30};
   case '6':return {14,16,16,30,17,17,14};case '7':return {31,1,2,4,8,8,8};
   case '8':return {14,17,17,14,17,17,14};case '9':return {14,17,17,15,1,1,14};
   case '.':return {0,0,0,0,0,6,6};case ',':return {0,0,0,0,6,6,4};
   case ':':return {0,6,6,0,6,6,0};case ';':return {0,6,6,0,6,6,4};
   case '-':return {0,0,0,31,0,0,0};case '+':return {0,4,4,31,4,4,0};
   case '=':return {0,0,31,0,31,0,0};case '/':return {1,2,2,4,8,8,16};
   case '|':return {4,4,4,4,4,4,4};case '_':return {0,0,0,0,0,0,31};
   case '(':return {2,4,8,8,8,4,2};case ')':return {8,4,2,2,2,4,8};
   case '[':return {14,8,8,8,8,8,14};case ']':return {14,2,2,2,2,2,14};
   case '%':return {17,2,4,8,16,17,0};case ' ':return {};default:return {14,17,1,2,4,0,4};
  }
 }
 void quad(float x,float y,float w,float h,float r,float g,float b,float a){
  Vertex p{x,y,r,g,b,a},q{x+w,y,r,g,b,a},s{x+w,y+h,r,g,b,a},t{x,y+h,r,g,b,a};
  vertices.insert(vertices.end(),{p,q,s,p,s,t});
 }
 public:
 void draw(int width,int height,const std::string& text){
  if(width<=0||height<=0)return;
  const float scale=width>=1000?2.f:1.f,cell=6*scale,line=9*scale;
  const int cols=std::max(10,int((width-24)/cell));
  std::vector<std::string> lines(1);
  for(char c:text){if(c=='\n'){lines.emplace_back();continue;}if(int(lines.back().size())>=cols)lines.emplace_back();lines.back()+=c;}
  vertices.clear();vertices.reserve(text.size()*120);
  quad(4,4,float(width-8),float(lines.size())*line+12,0,0,0,.72f);
  for(std::size_t n=0;n<lines.size();++n)for(std::size_t c=0;c<lines[n].size();++c){auto rows=glyph(lines[n][c]);
   for(int row=0;row<7;++row)for(int col=0;col<5;++col)if(rows[row]&(1<<(4-col)))quad(12+c*cell+col*scale,10+n*line+row*scale,scale,scale,.94f,.98f,1,1);
  }
  // The compatibility context is already used by MuJoCo 3.1.1. Save/restore its GL state.
  static auto push=proc<void(*)(GLbitfield)>("glPushAttrib"),push_client=proc<void(*)(GLbitfield)>("glPushClientAttrib");
  static auto pop=proc<void(*)()>("glPopAttrib"),pop_client=proc<void(*)()>("glPopClientAttrib");
  static auto disable=proc<void(*)(GLenum)>("glDisable"),enable=proc<void(*)(GLenum)>("glEnable");
  static auto mode=proc<void(*)(GLenum)>("glMatrixMode");
  static auto push_matrix=proc<void(*)()>("glPushMatrix"),pop_matrix=proc<void(*)()>("glPopMatrix"),identity=proc<void(*)()>("glLoadIdentity");
  static auto ortho=proc<void(*)(GLdouble,GLdouble,GLdouble,GLdouble,GLdouble,GLdouble)>("glOrtho");
  static auto blend=proc<void(*)(GLenum,GLenum)>("glBlendFunc"),polygon=proc<void(*)(GLenum,GLenum)>("glPolygonMode");
  static auto client=proc<void(*)(GLenum)>("glEnableClientState"),unclient=proc<void(*)(GLenum)>("glDisableClientState");
  static auto vertex=proc<void(*)(GLint,GLenum,GLsizei,const void*)>("glVertexPointer");
  static auto color=proc<void(*)(GLint,GLenum,GLsizei,const void*)>("glColorPointer");
  static auto draw_arrays=proc<void(*)(GLenum,GLint,GLsizei)>("glDrawArrays");
  static auto get_int=proc<void(*)(GLenum,GLint*)>("glGetIntegerv");
  static auto bind_buffer=proc<void(*)(GLenum,GLuint)>("glBindBuffer");
  GLint old_buffer=0;get_int(0x8894,&old_buffer);bind_buffer(0x8892,0);
  push(GL_ALL_ATTRIB_BITS);push_client(GL_CLIENT_VERTEX_ARRAY_BIT);
  disable(GL_DEPTH_TEST);disable(GL_LIGHTING);disable(GL_TEXTURE_2D);disable(GL_FOG);disable(GL_CULL_FACE);
  enable(GL_BLEND);blend(GL_SRC_ALPHA,GL_ONE_MINUS_SRC_ALPHA);polygon(GL_FRONT_AND_BACK,GL_FILL);
  mode(GL_PROJECTION);push_matrix();identity();ortho(0,width,height,0,-1,1);
  mode(GL_MODELVIEW);push_matrix();identity();
  client(GL_VERTEX_ARRAY);client(GL_COLOR_ARRAY);unclient(GL_NORMAL_ARRAY);unclient(GL_TEXTURE_COORD_ARRAY);
  vertex(2,GL_FLOAT,sizeof(Vertex),&vertices[0].x);color(4,GL_FLOAT,sizeof(Vertex),&vertices[0].r);
  draw_arrays(GL_TRIANGLES,0,static_cast<GLsizei>(vertices.size()));
  pop_matrix();mode(GL_PROJECTION);pop_matrix();pop_client();pop();bind_buffer(0x8892,old_buffer);
 }
};
