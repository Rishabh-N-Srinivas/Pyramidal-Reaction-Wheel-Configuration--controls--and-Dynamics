function [vertices,faces] = read3mfMesh(filename)
%READ3MFMESH Read the built triangle geometry from a 3MF package.
% Component and build-item transforms are applied; appearance is ignored.
    archive = java.util.zip.ZipFile(char(filename));
    cleanup = onCleanup(@() archive.close());
    entry = archive.getEntry('3D/3dmodel.model');
    if isempty(entry)
        entries = archive.entries();
        models = {};
        while entries.hasMoreElements()
            candidate = entries.nextElement();
            if endsWith(lower(string(candidate.getName())),'.model')
                models{end+1} = candidate; %#ok<AGROW>
            end
        end
        assert(numel(models)==1,'The 3MF must contain one identifiable model file.');
        entry = models{1};
    end
    stream = archive.getInputStream(entry);
    streamCleanup = onCleanup(@() stream.close());
    factory = javax.xml.parsers.DocumentBuilderFactory.newInstance();
    factory.setNamespaceAware(true);
    factory.setFeature('http://apache.org/xml/features/disallow-doctype-decl',true);
    document = factory.newDocumentBuilder().parse(stream);
    objects = document.getElementsByTagNameNS('*','object');
    items = document.getElementsByTagNameNS('*','item');
    assert(items.getLength()>0,'The 3MF model has no build items.');
    vertices = zeros(0,3);
    faces = zeros(0,3);
    for i = 0:items.getLength()-1
        item = items.item(i);
        [v,f] = objectMesh(char(item.getAttribute('objectid')), ...
            readTransform(item),{});
        faces = [faces; f+size(vertices,1)]; %#ok<AGROW>
        vertices = [vertices; v]; %#ok<AGROW>
    end

    function [v,f] = objectMesh(id,transform,ancestors)
        assert(~any(strcmp(ancestors,id)),'The 3MF contains a cyclic component reference.');
        object = [];
        for j = 0:objects.getLength()-1
            candidate = objects.item(j);
            if strcmp(char(candidate.getAttribute('id')),id)
                object = candidate;
                break
            end
        end
        assert(~isempty(object),'The 3MF references an unknown object.');
        nodes = object.getElementsByTagNameNS('*','vertex');
        triangles = object.getElementsByTagNameNS('*','triangle');
        v = zeros(nodes.getLength(),3);
        f = zeros(triangles.getLength(),3);
        for j = 1:size(v,1)
            node = nodes.item(j-1);
            v(j,:) = [number(node,'x'),number(node,'y'),number(node,'z')];
        end
        for j = 1:size(f,1)
            node = triangles.item(j-1);
            f(j,:) = [number(node,'v1'),number(node,'v2'),number(node,'v3')]+1;
        end
        assert(all(isfinite(v(:))) && all(isfinite(f(:))) && ...
            all(f(:)>=1 & f(:)<=size(v,1) & f(:)==fix(f(:))), ...
            'The 3MF contains invalid vertex coordinates or triangle indices.');
        v = [v ones(size(v,1),1)]*transform;
        v = v(:,1:3);
        components = object.getElementsByTagNameNS('*','component');
        for j = 0:components.getLength()-1
            component = components.item(j);
            assert(~component.hasAttribute('p:path') && ~component.hasAttribute('path'), ...
                'External 3MF component references are not supported.');
            [childVertices,childFaces] = objectMesh(char(component.getAttribute('objectid')), ...
                readTransform(component)*transform,[ancestors {id}]);
            f = [f; childFaces+size(v,1)]; %#ok<AGROW>
            v = [v; childVertices]; %#ok<AGROW>
        end
    end
end

function value = number(node,name)
    value = str2double(char(node.getAttribute(name)));
end

function transform = readTransform(node)
    transform = eye(4);
    if node.hasAttribute('transform')
        values = sscanf(char(node.getAttribute('transform')),'%f');
        assert(numel(values)==12 && all(isfinite(values)),'Invalid 3MF transform.');
        transform(:,1:3) = reshape(values,3,4).';
    end
end
