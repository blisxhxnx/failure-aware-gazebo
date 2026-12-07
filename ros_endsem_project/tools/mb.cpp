#include <assimp/Importer.hpp>
#include <assimp/scene.h>
#include <assimp/postprocess.h>
#include <cstdio>
#include <assimp/config.h>
#include <cfloat>
struct B{double mn[3]={DBL_MAX,DBL_MAX,DBL_MAX},mx[3]={-DBL_MAX,-DBL_MAX,-DBL_MAX};double s[3]={0,0,0};long n=0;};
void walk(const aiScene*sc,const aiNode*nd,aiMatrix4x4 M,B&b){M=M*nd->mTransformation;
 for(unsigned i=0;i<nd->mNumMeshes;i++){auto*m=sc->mMeshes[nd->mMeshes[i]];for(unsigned v=0;v<m->mNumVertices;v++){aiVector3D p=M*m->mVertices[v];double q[3]={p.x,p.y,p.z};for(int k=0;k<3;k++){if(q[k]<b.mn[k])b.mn[k]=q[k];if(q[k]>b.mx[k])b.mx[k]=q[k];b.s[k]+=q[k];}b.n++;}}
 for(unsigned c=0;c<nd->mNumChildren;c++)walk(sc,nd->mChildren[c],M,b);}
int main(int c,char**v){for(int i=1;i<c;i++){Assimp::Importer imp;imp.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION,true);const aiScene*sc=imp.ReadFile(v[i],0);if(!sc){printf("fail %s\n",v[i]);continue;}B b;walk(sc,sc->mRootNode,aiMatrix4x4(),b);
 printf("%-18s min[% .4f % .4f % .4f] max[% .4f % .4f % .4f] cen[% .4f % .4f % .4f]\n",v[i]+0,b.mn[0],b.mn[1],b.mn[2],b.mx[0],b.mx[1],b.mx[2],b.s[0]/b.n,b.s[1]/b.n,b.s[2]/b.n);}}
