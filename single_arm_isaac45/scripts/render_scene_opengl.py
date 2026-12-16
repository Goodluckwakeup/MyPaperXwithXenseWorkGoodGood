"""Low-memory OpenGL raster preview of real USD geometry and material groups."""
from pathlib import Path
import argparse,os,json
os.environ.setdefault('PYOPENGL_PLATFORM','glx')
import numpy as np
from pxr import Usd,UsdGeom,UsdShade
import glfw
from OpenGL import GL as gl
from OpenGL.GL.shaders import compileShader,compileProgram
from PIL import Image
p=argparse.ArgumentParser();p.add_argument('--scene',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();a.output.mkdir(exist_ok=False,parents=True)
software=os.environ['PYOPENGL_PLATFORM']=='osmesa'
glfw.init_hint(glfw.PLATFORM,glfw.PLATFORM_NULL if software else glfw.PLATFORM_X11);assert glfw.init();glfw.window_hint(glfw.VISIBLE,glfw.FALSE);glfw.window_hint(glfw.CONTEXT_VERSION_MAJOR,3);glfw.window_hint(glfw.CONTEXT_VERSION_MINOR,3);glfw.window_hint(glfw.OPENGL_PROFILE,glfw.OPENGL_CORE_PROFILE)
if software:glfw.window_hint(glfw.CONTEXT_CREATION_API,glfw.OSMESA_CONTEXT_API)
w,h=1280,960;win=glfw.create_window(w,h,'USD raster preview',None,None);assert win;glfw.make_context_current(win);glfw.swap_interval(0)
vs='''#version 330 core
layout(location=0) in vec3 position;layout(location=1) in vec3 normal;layout(location=2) in vec3 color;
uniform mat4 viewprojection;out vec3 N;out vec3 C;out vec3 P;
void main(){gl_Position=viewprojection*vec4(position,1);N=normal;C=color;P=position;}
'''
fs='''#version 330 core
in vec3 N;in vec3 C;in vec3 P;out vec4 frag;uniform vec3 eye;
void main(){vec3 n=normalize(N);if(!gl_FrontFacing)n=-n;vec3 light=normalize(vec3(.5,.5,1.5));float diff=max(dot(n,light),0.0);vec3 H=normalize(light+normalize(eye-P));float spec=pow(max(dot(n,H),0.0),45.0)*.08;vec3 rgb=C*(.55+.45*diff)+spec;frag=vec4(pow(clamp(rgb,0.0,1.0),vec3(1.0/2.2)),1);}
'''
program=compileProgram(compileShader(vs,gl.GL_VERTEX_SHADER),compileShader(fs,gl.GL_FRAGMENT_SHADER));stage=Usd.Stage.Open(str(a.scene.resolve()));parts=[]
def material_color(prim,default):
    material,_=UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    if material:
        shader=UsdShade.Shader(stage.GetPrimAtPath(str(material.GetPath())+'/Surface'))
        if shader:
            value=shader.GetInput('diffuseColor').Get()
            if value is not None:return np.array(value)
    return default
cubev=np.array([[-.5,-.5,-.5],[.5,-.5,-.5],[.5,.5,-.5],[-.5,.5,-.5],[-.5,-.5,.5],[.5,-.5,.5],[.5,.5,.5],[-.5,.5,.5]])
cubef=np.array([[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]])
for prim in stage.Traverse():
    if not (prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube)):continue
    if UsdGeom.Imageable(prim).ComputeVisibility()=='invisible':continue
    xf=np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
    if prim.IsA(UsdGeom.Cube):v=cubev*UsdGeom.Cube(prim).GetSizeAttr().Get();faces=cubef;face_map=np.arange(12)
    else:
        mesh=UsdGeom.Mesh(prim);v=np.array(mesh.GetPointsAttr().Get());counts=np.array(mesh.GetFaceVertexCountsAttr().Get());ids=np.array(mesh.GetFaceVertexIndicesAttr().Get());faces=[];face_map=[];offset=0
        for k,n in enumerate(counts):
            for j in range(1,n-1):faces.append([ids[offset],ids[offset+j],ids[offset+j+1]]);face_map.append(k)
            offset+=n
        faces=np.array(faces);face_map=np.array(face_map)
    if len(faces)==0:continue
    colors=np.tile(material_color(prim,np.array([.7,.7,.7])),(len(faces),1))
    if prim.IsA(UsdGeom.Mesh):
        mesh=UsdGeom.Mesh(prim);dc=mesh.GetDisplayColorAttr().Get()
        if dc:
            dc=np.array(dc);colors=np.tile(dc[0],(len(faces),1)) if len(dc)==1 else dc[face_map]
        colors[:]=material_color(prim,colors[0]) if UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0] else colors
        for subset in UsdGeom.Subset.GetAllGeomSubsets(mesh):
            indices=np.array(subset.GetIndicesAttr().Get());colors[np.isin(face_map,indices)]=material_color(subset.GetPrim(),colors[0])
    world=v@xf[:3,:3].T+xf[:3,3];tri=world[faces];norm=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0]);norm/=np.maximum(np.linalg.norm(norm,axis=1,keepdims=True),1e-12)
    parts.append(np.concatenate([tri.reshape(-1,3),np.repeat(norm,3,axis=0),np.repeat(colors,3,axis=0)],axis=1).astype(np.float32))
data=np.ascontiguousarray(np.vstack(parts));vao=gl.glGenVertexArrays(1);gl.glBindVertexArray(vao);vbo=gl.glGenBuffers(1);gl.glBindBuffer(gl.GL_ARRAY_BUFFER,vbo);gl.glBufferData(gl.GL_ARRAY_BUFFER,data.nbytes,data,gl.GL_STATIC_DRAW)
import ctypes
for i in range(3):gl.glEnableVertexAttribArray(i);gl.glVertexAttribPointer(i,3,gl.GL_FLOAT,False,36,ctypes.c_void_p(i*12))
gl.glEnable(gl.GL_DEPTH_TEST);gl.glDisable(gl.GL_CULL_FACE);gl.glUseProgram(program)
def look(eye,target):
    e=np.array(eye,float);f=np.array(target)-e;f/=np.linalg.norm(f);s=np.cross(f,[0,0,1]);s/=np.linalg.norm(s);u=np.cross(s,f);m=np.eye(4);m[:3,:3]=[s,u,-f];m[:3,3]=-m[:3,:3]@e;return m
def perspective(fov):
    f=1/np.tan(np.deg2rad(fov)/2);n=.01;far=30.;m=np.zeros((4,4));m[0,0]=f/(w/h);m[1,1]=f;m[2,2]=(far+n)/(n-far);m[2,3]=2*far*n/(n-far);m[3,2]=-1;return m
views=[('overview',(1.35,1.7,.95),(.25,.17,.12),43),('task',(.64,.38,.15),(.244,.015,.07),28),('layout',(1.15,1.4,1.8),(.30,.18,-.05),45)]
camera=UsdGeom.Camera(stage.GetPrimAtPath('/World/GlobalCamera'));cm=np.array(UsdGeom.Xformable(camera.GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
vertical_fov=float(np.degrees(2*np.arctan(camera.GetVerticalApertureAttr().Get()/(2*camera.GetFocalLengthAttr().Get()))))
views.append(('global',cm[:3,3].tolist(),(cm[:3,3]-cm[:3,2]).tolist(),vertical_fov))
for inspection_path,view_name in [('/World/BaseInspectionCamera','base_closeup'),('/World/MountInspectionCamera','mount_closeup'),('/World/CameraFrontInspectionCamera','camera_front')]:
    inspection=stage.GetPrimAtPath(inspection_path)
    if inspection:
        ic=UsdGeom.Camera(inspection);im=np.array(UsdGeom.Xformable(inspection).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T
        vf=float(np.degrees(2*np.arctan(ic.GetVerticalApertureAttr().Get()/(2*ic.GetFocalLengthAttr().Get()))));views.append((view_name,im[:3,3].tolist(),(im[:3,3]-im[:3,2]).tolist(),vf))
for name,eye,target,fov in views:
    matrix=np.ascontiguousarray((perspective(fov)@look(eye,target)).T,dtype=np.float32);gl.glUniformMatrix4fv(gl.glGetUniformLocation(program,'viewprojection'),1,False,matrix);gl.glUniform3f(gl.glGetUniformLocation(program,'eye'),*eye);gl.glViewport(0,0,w,h);gl.glClearColor(.33,.37,.4,1);gl.glClear(gl.GL_COLOR_BUFFER_BIT|gl.GL_DEPTH_BUFFER_BIT);gl.glDrawArrays(gl.GL_TRIANGLES,0,len(data));gl.glFinish();pixels=gl.glReadPixels(0,0,w,h,gl.GL_RGB,gl.GL_UNSIGNED_BYTE);im=Image.frombytes('RGB',(w,h),pixels).transpose(Image.Transpose.FLIP_TOP_BOTTOM);im.save(a.output/(name+'.png'))
result={'scene':str(a.scene.resolve()),'renderer':gl.glGetString(gl.GL_RENDERER).decode(),'method':'actual USD geometry OpenGL raster, no RTX/shadow certification','image_size':[w,h],'triangles':len(data)//3,'views':[v[0] for v in views],'source_physics_changed':False};(a.output/'result.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True);glfw.destroy_window(win);glfw.terminate()
