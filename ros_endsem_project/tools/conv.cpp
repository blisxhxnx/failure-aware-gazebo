#include <assimp/Importer.hpp>
#include <assimp/Exporter.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <assimp/config.h>
#include <cstdio>
int main(int c,char**v){Assimp::Importer imp;imp.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION,true);
 const aiScene*s=imp.ReadFile(v[1],aiProcess_Triangulate|aiProcess_PreTransformVertices|aiProcess_JoinIdenticalVertices|aiProcess_GenNormals);
 if(!s){printf("import fail %s\n",imp.GetErrorString());return 1;}
 unsigned long nv=0;for(unsigned i=0;i<s->mNumMeshes;i++)nv+=s->mMeshes[i]->mNumVertices;
 for(unsigned i=0;i<s->mNumMaterials;i++){aiColor4D col;if(s->mMaterials[i]->Get(AI_MATKEY_COLOR_DIFFUSE,col)==AI_SUCCESS)printf("mat%u diffuse %.2f %.2f %.2f\n",i,col.r,col.g,col.b);}
 Assimp::Exporter ex; if(ex.Export(s,"obj",v[2])!=AI_SUCCESS){printf("export fail %s\n",ex.GetErrorString());return 1;}
 printf("meshes %u verts %lu -> %s\n",s->mNumMeshes,nv,v[2]);}
