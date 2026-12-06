"""FlexBall camera support. All dimensions in mm. CadQuery 2.x.
Run: python camera_parts.py original_camera_foot.step output_directory
The four generated models are in local coordinates suitable for interchange.
"""
from pathlib import Path
import sys
import cadquery as cq

ROD_BORE = 6.25
M3_CLEAR = 3.4

def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,cq.Vector(x0,y0,z0))

def rounded_box(x0, x1, y0, y1, z0, z1, radius):
    shape = box(x0,x1,y0,y1,z0,z1)
    return cq.Workplane(obj=shape).edges("|Z").fillet(radius).val()

def drill(diameter, origin, axis, length):
    return cq.Solid.makeCylinder(diameter/2,length,cq.Vector(*origin),cq.Vector(*axis))

def z_bore(diameter, x, y, z0, z1):
    return drill(diameter,(x,y,z0),(0,0,1),z1-z0)

def pinch_bolt(y, z):
    # Head and hex nut bear on two parallel outside faces, 16 mm apart.
    return drill(M3_CLEAR,(-12,y,z),(1,0,0),24)

def tripod_foot(original):
    # Retain the fork and both side rails. Replace the distal flange.
    rails = original.intersect(box(-30,30,35,169,-1,24))
    shoe = rounded_box(-20,20,165,208,-4,9,4)
    socket = rounded_box(-8,8,183,205,8,34,1.5)
    part = rails.fuse(shoe,socket)
    part = part.cut(z_bore(ROD_BORE,0,192,2,36),
                    box(-0.7,0.7,192,207,8,36),pinch_bolt(199.5,24))
    # Single captive nut on the accessible side. The M3 x 20 cross pin
    # projects into the pre-existing transverse bore in the fixed base.
    ear = box(16.1,25,55.5,69.5,1,18)
    part = part.fuse(ear)
    part = part.cut(drill(M3_CLEAR,(14.9,62.5,10),(1,0,0),12),
                    box(19.1,22.1,59.55,65.45,6.65,20))
    # Original fork had a zero-clearance edge. Give the locating block
    # nominal XY clearance and a small allowance under the roof.
    pocket = rounded_box(-15.35,15.35,49.65,75.35,-0.1,15.25,1.8)
    return part.cut(pocket).clean()

def mast_splice():
    body = rounded_box(-8,8,-8,12,0,40,2)
    return body.cut(z_bore(ROD_BORE,0,0,-1,41),box(-0.7,0.7,0,13,-1,41),
                    box(-9,9,0,13,19.35,20.65),
                    pinch_bolt(7,9),pinch_bolt(7,31)).clean()

def elbow():
    # Mast bore passes through. Boom ends 7 mm before mast axis.
    part = rounded_box(-8,8,-32,12,0,25,1.5)
    return part.cut(z_bore(ROD_BORE,0,0,-1,26),
                    box(-0.7,0.7,0,13,-1,26),pinch_bolt(7.5,11),
                    drill(ROD_BORE,(0,-33,12),(0,1,0),26),
                    box(-0.7,0.7,-33,-7,12,26),pinch_bolt(-22,19.5)).clean()

def camera_mount():
    # PCB lens faces through the open frame. All bosses are on the
    # component side of the print bed. Camera rear and USB remain open.
    frame = rounded_box(-19.5,19.5,-19.5,19.5,0,4,3)
    frame = frame.cut(rounded_box(-14.3,14.3,-14.3,14.3,-1,5,2.8))
    root = rounded_box(-8,8,16.5,41,0,32,1.7)
    part = frame.fuse(root)
    for x in (-13.5,13.5):
        for y in (-13.5,13.5):
            part = part.fuse(z_bore(6.4,x,y,0,4),z_bore(4.8,x,y,3.9,7))
            part = part.cut(z_bore(2.4,x,y,-1,8))
    return part.cut(drill(ROD_BORE,(0,15,21),(0,1,0),28),
                    box(-0.7,0.7,15,42,21,33),pinch_bolt(29,27.5)).clean()

def make_parts(original):
    return {'01_side_foot':tripod_foot(original), '02_mast_splice':mast_splice(),
            '03_boom_elbow':elbow(), '04_Yahboom_camera_mount':camera_mount()}

if __name__=='__main__':
    original = cq.importers.importStep(sys.argv[1]).val()
    output = Path(sys.argv[2])
    output.mkdir(parents=True,exist_ok=True)
    for name,shape in make_parts(original).items():
        assert len(shape.Solids())==1 and shape.isValid(), name
        cq.exporters.export(shape,str(output/(name+'.step')))
        cq.exporters.export(shape,str(output/(name+'.stl')),tolerance=0.07,angularTolerance=0.10)
