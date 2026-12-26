function twin = Furuta_Simscape_View(ax)
% Render the seven File Solid blocks in Digital Model/Subsystem1.
% Only their triangulated STEP surfaces are cached. Read the rigid transforms,
% materials and file references from the saved SLX at startup. No solver or
% hardware session is started. Distances are in metres and angles in radians.
root=fileparts(mfilename('fullpath'));
model=fullfile(root,'Model','Furuta_Hold_PID.slx');
cache=load(fullfile(root,'Furuta_STEP_meshes.mat'),'parts');
cfg=read_blocks(model);
% Frame chain from World through motor shaft J1 and encoder spindle J2.
twin.J1=rigid(cfg{446});
mount=rigid(cfg{452});
axisFrame=mount*rigid(cfg{461});
twin.J2=axisFrame*rigid(cfg{486});
twin.tip=rigid(cfg{479})*rigid(cfg{478});
twin.arm=hgtransform('Parent',ax,'Tag','Revolute Joint1','Matrix',twin.J1);
twin.pend=hgtransform('Parent',twin.arm,'Tag','Encoder','Matrix',twin.J2);
parents={ax,ax,twin.arm,twin.arm,twin.arm,twin.pend,twin.pend};
poses={rigid(cfg{444}),rigid(cfg{445}),rigid(cfg{453}),mount*rigid(cfg{460}),...
       axisFrame*rigid(cfg{485}),rigid(cfg{466}),rigid(cfg{480})};
solids=[441 442 451 458 487 467 477];
twin.solids=gobjects(size(solids));
for j=1:numel(solids)
    b=cfg{solids(j)};
    [~,nm,ext]=fileparts(b.ExtGeomFileName);
    k=find(strcmpi({cache.parts.file},[nm ext]),1);
    assert(~isempty(k),'STEP cache missing %s%s.',nm,ext);
    part=cache.parts(k);
    T=poses{j};
    v=part.V*T(1:3,1:3)' + T(1:3,4)';
    n=part.norm*T(1:3,1:3)';
    twin.solids(j)=patch('Parent',parents{j},'Faces',part.F,'Vertices',v,...
        'VertexNormals',n,'FaceColor',numbers(b.GraphicDiffuseColor),...
        'EdgeColor','none','FaceLighting','gouraud','SpecularStrength',0.28,...
        'AmbientStrength',0.82,'DiffuseStrength',0.90,'Tag',part.name,...
        'DisplayName',part.file,'HitTest','off');
end
end

function cfg=read_blocks(model)
% SLX system IDs refer to the six body subsystems in Furuta_Hold_PID.
% Resolve numeric parameters without evaluating expressions in model text.
archive=java.util.zip.ZipFile(java.io.File(model));
done=onCleanup(@() archive.close());
cfg=cell(1,500);
for id=[440 449 457 483 464 475]
    item=archive.getEntry(sprintf('simulink/systems/system_%d.xml',id));
    assert(~isempty(item),'Simscape subsystem %d missing from %s.',id,model);
    source=archive.getInputStream(item);
    doc=xmlread(source); source.close();
    blocks=doc.getElementsByTagName('Block');
    for i=0:blocks.getLength()-1
        block=blocks.item(i);
        sid=str2double(char(block.getAttribute('SID')));
        fields=block.getElementsByTagName('P');
        b=struct;
        for j=0:fields.getLength()-1
            p=fields.item(j);
            name=char(p.getAttribute('Name'));
            if startsWith(name,{'Translation','Rotation','ExtGeomFileName','GraphicDiffuseColor'}) && isvarname(name)
                b.(name)=char(p.getTextContent());
            end
        end
        cfg{sid}=b;
    end
end
end

function T=rigid(b)
T=eye(4);
switch b.TranslationMethod
    case 'Cartesian'
        assert(strcmp(b.TranslationCartesianOffsetUnits,'mm'))
        T(1:3,4)=numbers(b.TranslationCartesianOffset)'/1000;
    case 'StandardAxis'
        assert(strcmp(b.TranslationStandardOffsetUnits,'mm'))
        T(1:3,4)=unit_axis(b.TranslationStandardAxis)*str2double(b.TranslationStandardOffset)/1000;
    case 'None'
    otherwise
        error('Unsupported translation method %s',b.TranslationMethod)
end
switch b.RotationMethod
    case 'RotationMatrix'
        T(1:3,1:3)=reshape(numbers(b.RotationMatrix),3,3)';
    case 'StandardAxis'
        assert(strcmp(b.RotationAngleUnits,'deg'))
        T=T*makehgtform('axisrotate',unit_axis(b.RotationStandardAxis)',deg2rad(str2double(b.RotationAngle)));
    case 'None'
    otherwise
        error('Unsupported rotation method %s',b.RotationMethod)
end
assert(all(isfinite(T(:))) && abs(det(T(1:3,1:3))-1)<1e-6,'Invalid rigid transform.');
end

function v=unit_axis(label)
v=double('XYZ'==label(end))';
if label(1)=='-',v=-v;end
end

function v=numbers(s)
v=sscanf(regexprep(s,'[\[\];,]',' '),'%f')';
end
