// OpenGL 3.3 core from the platform's own headers, no loader (as ../drive does). Include before any
// engine_simulator header: its common.hpp pulls in the legacy gl.h, which then only adds declarations.
#pragma once
#ifdef __APPLE__
#ifndef GL_SILENCE_DEPRECATION
#define GL_SILENCE_DEPRECATION
#endif
#define GL_DO_NOT_WARN_IF_MULTI_GL_VERSION_HEADERS_INCLUDED
#include <OpenGL/gl3.h>
#else
#include <GL/gl.h>
#include <GL/glext.h>
#endif
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace gl {

inline GLuint compile(GLenum kind, const std::string &src, const char *what) {
    GLuint s = glCreateShader(kind);
    const char *p = src.c_str();
    glShaderSource(s, 1, &p, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) {
        char log[4096];
        glGetShaderInfoLog(s, sizeof log, nullptr, log);
        throw std::runtime_error(std::string(what) + (kind == GL_VERTEX_SHADER ? " vertex" : " fragment") + " shader: " + log);
    }
    return s;
}

struct program {
    GLuint id = 0;
    std::unordered_map<std::string, GLint> where;
    void build(const std::string &vs, const std::string &fs, const char *what) {
        GLuint v = compile(GL_VERTEX_SHADER, vs, what), f = compile(GL_FRAGMENT_SHADER, fs, what);
        id = glCreateProgram();
        glAttachShader(id, v);
        glAttachShader(id, f);
        glLinkProgram(id);
        glDeleteShader(v);
        glDeleteShader(f);
        GLint ok = 0;
        glGetProgramiv(id, GL_LINK_STATUS, &ok);
        if (!ok) {
            char log[4096];
            glGetProgramInfoLog(id, sizeof log, nullptr, log);
            throw std::runtime_error(std::string(what) + " program: " + log);
        }
    }
    GLint at(const char *n) {
        auto it = where.find(n);
        if (it != where.end()) return it->second;
        return where[n] = glGetUniformLocation(id, n);
    }
    void use() const { glUseProgram(id); }
    void set(const char *n, int v) { glUniform1i(at(n), v); }
    void set(const char *n, float v) { glUniform1f(at(n), v); }
    void set(const char *n, float a, float b) { glUniform2f(at(n), a, b); }
    void set(const char *n, float a, float b, float c) { glUniform3f(at(n), a, b, c); }
    void set(const char *n, float a, float b, float c, float d) { glUniform4f(at(n), a, b, c, d); }
    void mat(const char *n, const float *m, int count = 1) { glUniformMatrix4fv(at(n), count, GL_FALSE, m); }
};

}  // namespace gl
